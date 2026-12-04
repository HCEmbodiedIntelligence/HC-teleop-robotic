"""Project optional binary hands from independent measured and commanded MCAP sources."""
from bisect import bisect_right
import re

from ..robot.binary_grip import BinaryGrip

SIDES = ('left', 'right')
HAND_COMMANDS = {f'/action/{side}_hand/joint_states': side for side in SIDES}


def hand_selection(value):
    if value is True or value == 'both':
        return SIDES
    if value is False or value is None or value == 'none':
        return ()
    items = value.split(',') if isinstance(value, str) else value
    if not isinstance(items, (list, tuple)):
        raise ValueError('record_hands must select configured hand groups')
    sides = []
    for item in items:
        if not isinstance(item, str):
            raise ValueError('Invalid recording hand group')
        group = item.strip()
        if group not in SIDES and not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*_hand', group):
            raise ValueError(f'Invalid recording hand group: {group!r}')
        side = group.removesuffix('_hand')
        if side in sides:
            raise ValueError(f'Duplicate recording hand group: {group!r}')
        sides.append(side)
    return tuple(side for side in SIDES if side in sides) if set(sides) <= set(SIDES) else tuple(sides)


def hand_selection_label(sides):
    if not sides:
        return 'none'
    if tuple(sides) == SIDES:
        return 'both'
    return ','.join(side if side in SIDES else side+'_hand' for side in sides)


def logical_grip_groups(info):
    return {group_name: group['joint_names'][0]
            for group_name, group in info.get('groups', {}).items()
            if group.get('command_semantics') == 'binary_grasp'}


class GripTrack:
    def __init__(self, topic, *, bit=None, calibration=None, marker=False, complete=False, nullable=False):
        self.topic, self.bit, self.complete = topic, bit, complete
        self.calibration, self.marker = calibration, marker
        self.nullable = nullable
        self.samples, self.headers = [], []

    def observe(self, message, log_ns, header_ns):
        names, positions = message.name, message.position
        if self.complete and (header_ns is None or header_ns <= 0):
            return  # A logical sample must identify its control tick.
        if self.bit:
            if self.nullable:
                # Another hand's unknown field does not invalidate a named bit.
                missing = len(names) != len(positions) or names.count(self.bit) != 1
            else:
                if len(names) != len(positions) or (self.complete and len(set(names)) != len(names)):
                    return
                missing = self.bit not in names
            if missing:
                if self.complete:
                    self.samples.append((log_ns, None))
                    self.headers.append(header_ns)
                return
            value = positions[names.index(self.bit)]
            bit = float(value) if value in (0., 1.) else None
        else:
            # Shared publishers can carry the opposite hand, or only the arms.
            if not any(n in names for n in self.calibration.command_names):
                return
            bit = self.calibration.decode(names, positions, use_marker=self.marker)
        self.samples.append((log_ns, bit))
        self.headers.append(header_ns)


class RecordingGrips:
    def __init__(self, sides, info, profile, *, nullable_logical=False, logical_state_topic=None, state_only=False):
        self.logical_topic = info.get('endpoints', {}).get('grip_targets')
        self.public_state_topic = logical_state_topic
        self.nullable = bool(nullable_logical and self.logical_topic)
        self.features = ('observation.state',) if state_only else ('observation.state', 'action')
        self.groups = logical_grip_groups(info)
        self.names = [self.groups.get(side+'_hand', side+'_grip') for side in sides]
        self.candidates = {}
        self.by_topic = {}
        for side, name in zip(sides, self.names):
            group = info.get('groups', {}).get(side+'_hand', {})
            cal = group.get('grip_calibration')
            calibration = BinaryGrip.from_description(name, cal) if cal else None
            if not self.logical_topic and calibration is None and profile != 'x1':
                raise ValueError(f'{name}: recording has no verified hand calibration')
            for kind in self.features:
                state = kind == 'observation.state'
                tracks = []
                if self.logical_topic:
                    topic = logical_state_topic if state and logical_state_topic else self.logical_topic
                    field = name if state and logical_state_topic else name + ('.state' if state else '.action')
                    tracks.append(GripTrack(topic, bit=field, complete=True, nullable=self.nullable))
                elif calibration:
                    public = (group.get('joint_states') if state else group.get('commanded_joint_states'))
                    if public:
                        tracks.append(GripTrack(public, bit=name))
                    topic = group['native_state_topic' if state else 'native_command_topic']
                    tracks.append(GripTrack(topic, calibration=calibration, marker=not state))
                elif not state:
                    # Current X1 hand topics emit ['gripper', 'gripper_bin']; historical
                    # X1 bags carried R_ban/L_ban.
                    tracks.append(GripTrack(f'/action/{side}_hand/joint_states', bit='gripper_bin'))
                    tracks.append(GripTrack(f'/action/{side}_hand/joint_states', bit=side[0].upper()+'_ban'))
                self.candidates[kind, name] = tracks
                for track in tracks:
                    self.by_topic.setdefault(track.topic, []).append(track)

    def finish(self, clock):
        self.timeline, self.sources = {}, {}
        for (kind, name), candidates in self.candidates.items():
            track = next((t for t in candidates if t.complete or any(v is not None for _, v in t.samples)), None)
            self.sources.setdefault(kind, {})[name] = track.topic if track else None
            samples = self.timeline[kind, name] = []
            if track:
                _, retimed = clock(track.samples, track.headers)
                last, value = -1, 0.
                for stamp, bit in retimed:
                    if bit is not None:
                        last, value = stamp, bit
                    elif track.complete and not self.nullable:
                        last, value = -1, 0.
                    samples.append((stamp, (value, last, bit is not None)))

    def append(self, row, stamp, max_age_ns):
        for kind, mask, times in (('observation.state', 'state_valid', 'observation.state_time_ns'),
                                  ('action', 'action_valid', 'action.source_time_ns')):
            if kind not in self.features:
                continue
            values, validity, stamps = [], [], []
            for name in self.names:
                samples = self.timeline[kind, name]
                idx = bisect_right(samples, stamp, key=lambda sample: sample[0]) - 1
                value, last, active = samples[idx][1] if idx >= 0 else (0., -1, False)
                valid = active and 0 <= stamp-last <= max_age_ns
                if self.public_state_topic and kind == 'observation.state' and not valid:
                    value, last = None, -1
                values.append(value if valid or not self.nullable else None)
                validity.append(valid)
                stamps.append(last)
            row['values'][kind] = row['values'][kind] + values
            row[mask] = row[mask] + validity
            row[times] = row[times] + stamps
