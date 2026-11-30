"""Project verified Motion source messages on a task's unchanged state timeline."""

from bisect import bisect_right
import json
from math import isfinite

MOTION_CAPTURE_KEY = 'hc_motion_capture_contract'
MOTION_CAPTURE_VERSION = 'published-body-logical-grip/v1'
STATE = '/observation/joint_states'
REQUEST = '/action/joint_states'
COMMAND = '/status/motion/commanded_joint_states'
GRIPS = '/status/motion/grip_targets'


def supports_motion_capture(info):
    recording = info.get('recording') or {}
    endpoints = info.get('endpoints') or {}
    state = (recording.get('state', {}).get('name_domain'), endpoints.get('joint_states'))
    return (
        state in {('public_name', STATE), ('model_name', '/status/motion/joint_states')}
        and endpoints.get('commanded_joint_states') == COMMAND
        and endpoints.get('grip_targets') == GRIPS
    )


def standard_motion_mapping(snapshot):
    adapter = snapshot['effective_adapter']
    if snapshot['source_format'] == 'LEROBOT_V3':
        sources = adapter['feature_sources']
        return all(
            sources.get(key, key) == expected
            for key, decl in snapshot['output']['features'].items()
            for role, expected in (('state', 'observation.state'), ('action', 'action'))
            if decl.get('role') == role or key == expected
        )
    config = adapter['configuration']
    for role in ('state', 'action'):
        source_axes = config.get(role + '_joint_names') or config.get('joint_names')
        axes = declared_motion_axes(snapshot, role)
        if source_axes and axes and list(source_axes) != list(axes):
            return False
    return (
        (config.get('time_source') or snapshot['output'].get('time_source')) == 'STATE_LOG_TIME'
        and config.get('alignment_policy', 'PRESERVE') == 'PRESERVE'
        and config.get('state_topic') == STATE
        and config.get('action_topic') in (REQUEST, COMMAND)
        and not config.get('derive_action_from_next_state')
        and not ({'observation.state', 'action'} & config.get('numeric_sources', {}).keys())
    )


def declared_motion_axes(snapshot, role):
    feature = 'action' if role == 'action' else 'observation.state'
    sources = snapshot['effective_adapter'].get('feature_sources', {})
    declared = [
        spec.get('names')
        for key, spec in snapshot['output']['features'].items()
        if sources.get(key, key) == feature or spec.get('role') == role
    ]
    if len(declared) > 1 and any(names != declared[0] for names in declared):
        raise ValueError(f'Conflicting frozen joint axes for {feature}')
    config = snapshot['effective_adapter'].get('configuration', {})
    return (
        (declared[0] if declared else None)
        or config.get(role + '_joint_names')
        or config.get('joint_names')
        or None
    )


def capture_backend(metadata, info=None):
    info = info if info is not None else json.loads(metadata.get('robot_api_info') or '{}')
    if not supports_motion_capture(info) or metadata.get('profile_id') != info.get('profile_id'):
        return None
    if (
        info['recording']['state']['name_domain'] == 'public_name'
        and metadata.get('robot_api_schema') == info.get('schema')
        and metadata.get('robot_api_revision') == info.get('revision')
        and info.get('revision')
    ):
        return 'motion'
    if (
        info['recording']['state']['name_domain'] == 'model_name'
        and not metadata.get('robot_api_schema')
        and metadata.get('hc_capture_driver_backend') == 'v23'
        and metadata.get('hc_capture_driver_revision') == info.get('revision')
        and info.get('revision')
    ):
        return 'v23'
    return None


def projection_for_capture(metadata, validated_primary, validated_lerobot=None):
    version = metadata.get(MOTION_CAPTURE_KEY)
    if version is None:
        return None
    if (
        version != MOTION_CAPTURE_VERSION
        or not validated_primary
        or metadata.get('capture_mode')
        or not metadata.get('recording_id')
        or validated_primary['recording_id'] != metadata['recording_id']
    ):
        raise ValueError('Invalid frozen Motion capture contract or recording identity')
    snapshot = validated_lerobot or validated_primary
    if not standard_motion_mapping(validated_primary) or not standard_motion_mapping(snapshot):
        raise ValueError('Frozen Motion capture conflicts with explicit source mapping')
    if validated_lerobot is not None and validated_lerobot != validated_primary:
        if (
            validated_lerobot['source_format'] != 'LEROBOT_V3'
            or validated_lerobot['recording_id'] != metadata['recording_id'] + '-lerobot'
            or any(
                validated_primary.get(k) != validated_lerobot.get(k)
                for k in (
                    'plan_revision',
                    'scheme',
                    'mapping_version',
                    'mapping_sha256',
                    'output_contract_sha256',
                    'organization_id',
                    'robot_id',
                    'collection_task_id',
                )
            )
        ):
            raise ValueError('Inconsistent frozen Motion capture snapshots')
    info = json.loads(metadata['robot_api_info'])
    if not capture_backend(metadata, info):
        raise ValueError('Frozen Motion robot identity disagrees with discovery')
    projection = MotionCaptureProjection(
        info, declared_motion_axes(snapshot, 'state'), declared_motion_axes(snapshot, 'action')
    )
    units = {j['public_name']: j['unit'] for j in info['joints']}
    aliases = {
        'radian': 'rad',
        'radians': 'rad',
        'meter': 'm',
        'meters': 'm',
        'metre': 'm',
        'metres': 'm',
        'unitless': '1',
        'dimensionless': '1',
    }
    sources = snapshot['effective_adapter'].get('feature_sources', {})
    for key, decl in snapshot['output']['features'].items():
        field = sources.get(key, key)
        if decl.get('role') == 'state' or field == 'observation.state':
            axes = projection.state_names
        elif decl.get('role') == 'action' or field == 'action':
            axes = projection.action_names
        else:
            continue
        shape, wanted = decl.get('shape'), decl.get('units')
        if shape is not None and list(shape) != [len(axes)]:
            raise ValueError(f'Frozen {key} shape differs from its declared axes')
        actual = [units[projection.body.get(axis, axis)] for axis in axes]
        if wanted and [aliases.get(unit, unit) for unit in wanted] != actual:
            raise ValueError(f'Frozen {key} units are incompatible with its source axes')
    return projection


class MotionCaptureProjection:
    """Use each measured state frame once and join only causal, fresh source headers."""

    def __init__(self, info, state_names=None, action_names=None):
        if not supports_motion_capture(info):
            raise ValueError('Missing Motion published body and logical grip contract')
        self.state_topic, self.action_topic, self.grip_topic = STATE, COMMAND, GRIPS
        self.native_state = info['recording']['state']['name_domain'] == 'model_name'
        body = info['recording']['body']
        joints = {j['public_name']: j for j in info['joints']}
        available = {}
        self.public = {}
        for public, model in zip(body['joint_names'], body['model_names'], strict=True):
            joint = joints[public]
            if joint['model_name'] != model:
                raise ValueError(f'Inconsistent Motion source joint {public}')
            self.public[public] = (model, joint['scale'], joint['offset'])
            for name in (model, public):
                if name in available and available[name] != public:
                    raise ValueError(f'Ambiguous Motion source joint {name}')
                available[name] = public
        self.state_input = {
            model if self.native_state else public: public for public, (model, _, _) in self.public.items()
        }
        hands = [info['groups'][group]['joint_names'][0] for group in info['recording']['hands']]
        self.hands = set(hands)
        if self.hands & available.keys():
            raise ValueError('Overlapping Motion body and logical grip axes')
        default = list(body['model_names']) + hands
        self.state_names = list(default if state_names is None else state_names)
        self.action_names = list(default if action_names is None else action_names)
        self.body = {}
        for names in (self.state_names, self.action_names):
            if not names or len(set(names)) != len(names):
                raise ValueError('Frozen Motion joint names must be unique and nonempty')
            for name in names:
                if name not in self.hands:
                    if name not in available:
                        raise ValueError(f'Frozen axis {name} has no Motion source')
                    self.body[name] = available[name]
        self.state_fields = {self.body[n] for n in self.state_names if n in self.body}
        self.command_fields = {self.body[n] for n in self.action_names if n in self.body}
        self.logical_fields = [
            (kind, name)
            for kind, axes in (('state', self.state_names), ('action', self.action_names))
            for name in axes
            if name in self.hands
        ]
        self.max_age = info['recording'].get('timing', {}).get('joint_max_age_ns', 30_000_000)
        if type(self.max_age) is not int or not 0 <= self.max_age <= 30_000_000:
            raise ValueError('Motion source alignment exceeds the 30 ms recording window')
        self.states = []
        self.tracks = {}

    def observe(self, topic, log_ns, header_ns, names, positions):
        if topic not in (STATE, COMMAND, GRIPS):
            return
        if type(header_ns) is not int or header_ns <= 0:
            raise ValueError(f'Missing source header on {topic}')
        if len(names) != len(positions) or len(set(names)) != len(names):
            raise ValueError(f'Malformed JointState on {topic}')
        values = dict(zip(names, positions))
        if topic == STATE:
            self.states.append(
                (
                    log_ns,
                    header_ns,
                    {
                        self.state_input[k]: v
                        for k, v in values.items()
                        if self.state_input.get(k) in self.state_fields
                    },
                )
            )
        elif topic == COMMAND:
            for name, value in values.items():
                if name in self.command_fields:
                    self.tracks.setdefault(('command', name), []).append((header_ns, value))
        else:
            for kind, side in self.logical_fields:
                value = values.get(side + '.' + kind)
                if value is not None and value not in (0.0, 1.0):
                    raise ValueError(f'Invalid logical {side}.{kind} on {topic}')
                # A missing logical field explicitly invalidates the previous sample.
                self.tracks.setdefault((kind, side), []).append((header_ns, value))

    def native_command(self, names, positions):
        if len(names) != len(positions) or len(set(names)) != len(names):
            raise ValueError('Malformed published body command during frozen replay')
        models, values = [], []
        for name, position in zip(names, positions):
            if name in self.public:
                model, scale, offset = self.public[name]
                if not isfinite(position):
                    raise ValueError(f'Invalid published body command for {name}')
                models.append(model)
                values.append(scale * position + offset)
        return (models, values) if models else None

    def rows(self):
        for log_ns, state, action, _, _ in self.rows_with_sources():
            yield log_ns, state, action

    def rows_with_sources(self):
        if not self.states:
            raise ValueError('No measured state frames in frozen Motion capture')
        for track, samples in self.tracks.items():
            samples.sort(key=lambda sample: sample[0])
            for first, second in zip(samples, samples[1:]):
                if first[0] == second[0] and first[1] != second[1]:
                    raise ValueError(f'Ambiguous Motion {track} at source time {first[0]}')
        previous = -1
        for log_ns, header_ns, state in self.states:
            if log_ns <= previous:
                raise ValueError('Frozen Motion state log timestamps must strictly increase')
            previous = log_ns
            vectors, stamps = [], []
            for kind, names in (('state', self.state_names), ('action', self.action_names)):
                vector, times = [], []
                for name in names:
                    public = self.body.get(name)
                    if kind == 'state' and public is not None:
                        value = state.get(public)
                        source_ns = header_ns
                    else:
                        track = (kind, name) if public is None else ('command', public)
                        samples = self.tracks.get(track, ())
                        i = bisect_right(samples, header_ns, key=lambda sample: sample[0]) - 1
                        source_ns, value = samples[i] if i >= 0 else (-1, None)
                        if header_ns - source_ns > self.max_age:
                            value = None
                    if value is None or not isfinite(value):
                        raise ValueError(
                            f'Missing fresh Motion {kind}.{name} at state source time {header_ns}'
                        )
                    if public is not None:
                        model, scale, offset = self.public[public]
                        if self.native_state and kind == 'state':
                            if name != model:
                                value = (value - offset) / scale
                        elif name == model:
                            value = scale * value + offset
                    vector.append(value)
                    times.append(source_ns)
                vectors.append(vector)
                stamps.append(times)
            yield log_ns, vectors[0], vectors[1], stamps[0], stamps[1]
