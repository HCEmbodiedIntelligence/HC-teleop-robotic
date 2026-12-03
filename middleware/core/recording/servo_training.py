"""Project selected public Servo events into the same epoch grid online and offline."""
from bisect import bisect_right, insort_right
from math import isfinite

from .public_servo import public_servo_topics
from .recording_time import JOINT_MAX_AGE_NS

SCHEMA = 'hc-public-servo-actions/v1'
POSE_FIELDS = ('x', 'y', 'z', 'qx', 'qy', 'qz', 'qw')


class PublicActionGrid:
    def __init__(self, info, hands=None):
        timing = info.get('recording', {}).get('timing', {})
        self.max_age_ns = timing.get('joint_max_age_ns', JOINT_MAX_AGE_NS)
        if type(self.max_age_ns) is not int or self.max_age_ns < 0:
            raise ValueError('recording.timing.joint_max_age_ns must be a nonnegative integer')
        self.topics = {}
        self.names = []
        self.units = []
        self.groups = {}
        self._opposite = {}
        profiles = info['groups']
        declared = public_servo_topics(info)
        joints, grippers, poses = {}, {}, {}
        self._binary = set()
        for group, spec in sorted(profiles.items()):
            is_hand = spec.get('command_semantics') == 'binary_grasp'
            if is_hand and hands is not None and group not in hands:
                continue
            for mode in ('servo_j', 'servo_p'):
                topic = spec.get('endpoints', {}).get(mode)
                if topic not in declared:
                    continue
                axes = tuple(spec['joint_names'])
                self.topics[topic] = declared[topic]
                self.groups[topic] = axes
                if mode == 'servo_p':
                    poses[topic] = tuple(f'{group}.servo_p.{field}' for field in POSE_FIELDS)
                else:
                    target = grippers if is_hand else joints
                    for name, unit in zip(axes, spec['units'], strict=True):
                        if target.setdefault(name, unit) != unit:
                            raise ValueError(f'Inconsistent public unit for {name}')
                    if is_hand:
                        self._binary.add(topic)
        preferred = info.get('recording', {}).get('body', {}).get('joint_names', ())
        for name in dict.fromkeys([*(n for n in preferred if n in joints), *joints, *grippers]):
            self.names.append(name)
            self.units.append(joints[name] if name in joints else grippers[name])
        for fields in poses.values():
            self.names.extend(fields)
            self.units.extend(('m', 'm', 'm', '1', '1', '1', '1'))
        self._pose = poses
        self._tracks = {name: [] for name in self.names}
        for name in joints:
            self._opposite[name] = [field for topic, fields in poses.items()
                                    if name in self.groups[topic] for field in fields]

    def _append(self, name, stamp, value):
        history = self._tracks[name]
        if not history or stamp >= history[-1][0]:
            history.append((stamp, value))
        else:
            insort_right(history, (stamp, value), key=lambda entry: entry[0])

    def observe(self, topic, stamp_ns, name=(), position=(), pose=()):
        if topic not in self.topics:
            return False
        if stamp_ns <= 0:
            raise ValueError('A public Servo event requires a positive timestamp')
        if topic in self._pose:
            names, values = self._pose[topic], pose
            cleared = self.groups[topic]
        else:
            names, values = tuple(name), position
            if (not names or len(set(names)) != len(names) or
                    not set(names).issubset(self.groups[topic])):
                raise ValueError(f'Unexpected public axes on {topic}')
            if topic in self._binary and (names != self.groups[topic] or list(values) not in ([0.], [1.])):
                raise ValueError(f'Invalid logical gripper action on {topic}')
            cleared = {other for axis in names for other in self._opposite.get(axis, ())}
        if len(names) != len(values) or not all(isfinite(v) for v in values):
            raise ValueError(f'Invalid public target on {topic}')
        for axis in cleared:
            if axis in self._tracks:
                self._append(axis, stamp_ns, None)
        for axis, value in zip(names, values, strict=True):
            self._append(axis, stamp_ns, float(value))
        return True

    def sample(self, grid_ns, fps):
        # Both writers supply a timestamp on the observation grid. Freshness
        # depends on the source clock, independent of the chosen frame rate.
        if type(fps) is not int or fps <= 0:
            raise ValueError('fps must be a positive integer')
        values, valid, stamps = [], [], []
        for history in self._tracks.values():
            index = bisect_right(history, grid_ns, key=lambda entry: entry[0]) - 1
            stamp, value = history[index] if index >= 0 else (-1, None)
            present = value is not None and 0 <= grid_ns - stamp <= self.max_age_ns
            values.append(value if present else None)
            valid.append(present)
            stamps.append(stamp if present else -1)
        return values, valid, stamps

    def discard_before(self, stamp_ns):
        """Keep the most recent event at the boundary for subsequent frame alignment."""
        for history in self._tracks.values():
            index = bisect_right(history, stamp_ns, key=lambda entry: entry[0])
            if index > 1:
                del history[:index - 1]
