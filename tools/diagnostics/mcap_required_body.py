"""Required dual-arm coverage in the original JointState messages of an ordinary HC recording."""
import bisect
from itertools import chain
import json
import math

from middleware.core.recording.recording_cdr import read_joint_state
from middleware.core.recording.recording_time import JOINT_MAX_AGE_NS, epoch_grid

STATE = '/observation/joint_states'
ACTION = '/action/joint_states'
PUBLISHED = '/status/motion/commanded_joint_states'


def axis_mapping(profile):
    body = profile['recording']['body']
    public = body['joint_names']
    native = body['model_names']
    if len(set(public)) != len(public) or len(set(native)) != len(native) or len(native) != len(public):
        raise ValueError('ambiguous required body mapping')
    mapping = dict(zip(public, native))
    groups = [profile['groups'][group]['joint_names'] for group in ('left_arm', 'right_arm')]
    names = [name for group in groups for name in group]
    if not all(groups) or len(set(names)) != len(names):
        raise ValueError('invalid required arm axes')
    aliases = {}
    for name in names:
        for alias in (name, mapping[name]):
            if aliases.setdefault(alias, name) != name:
                raise ValueError('ambiguous native/public arm axis')
    return aliases


class RequiredBody:
    def __init__(self, metadata):
        session = metadata.get('hc_teleop.session', {})
        if any(session.get(k) for k in ('capture_mode', 'capture_snapshot', 'capture_snapshots')):
            raise ValueError('expected ordinary HC recording, found a task/intervention capture')
        profile = json.loads(session.get('robot_api_info') or '{}')
        recording = profile['recording']
        self.mapping = axis_mapping(profile)
        self.names = tuple(dict.fromkeys(self.mapping.values()))
        self.subset_topic = None
        action = ACTION
        if (session.get('robot_api_schema') == 'hc-robot-api/v1' and
                recording.get('state', {}).get('name_domain') == 'public_name'):
            command = recording['commanded_state']
            if command.get('topic') != PUBLISHED:
                raise ValueError('Motion recording requires a declared published command topic')
            action = PUBLISHED
            self.mapping = {n: n for n in self.names}
            if command.get('position_layout') == 'finite_named_subset':
                self.subset_topic = action
                self.body_names = set(recording['body']['joint_names'])
        self.samples = {topic: [] for topic in (STATE, action)}

    def observe(self, topic, kind, encoding, stamp, receipt, raw):
        if topic not in self.samples:
            return
        invalid = self.names
        reason = None
        subset = topic == self.subset_topic
        layout = ()
        if kind != 'sensor_msgs/msg/JointState' or encoding != 'cdr':
            reason = 'unexpected_schema_or_encoding'
        else:
            try:
                fields = read_joint_state(raw)
                if len(fields.name) != len(fields.position) or len(set(fields.name)) != len(fields.name):
                    raise ValueError('invalid joint layout')
                layout = tuple(fields.name)
                if subset and (not layout or not self.body_names.issuperset(layout)):
                    raise ValueError('invalid published command names')
                if subset:
                    invalid = tuple(name for name, value in zip(layout, fields.position) if not math.isfinite(value))
                else:
                    known = {}
                    for name, value in zip(layout, fields.position):
                        axis = self.mapping.get(name)
                        if axis is not None:
                            if axis in known:
                                raise ValueError('duplicate native/public axis')
                            known[axis] = value
                    invalid = tuple(axis for axis in self.names if not math.isfinite(known.get(axis, math.nan)))
                if invalid:
                    reason = 'missing_or_nonfinite_axis'
            except ValueError:
                reason = 'invalid_joint_message'
        if subset:
            if not stamp and reason is None:
                invalid, reason = layout, 'missing_source_stamp'
            self.samples[topic].append((stamp or receipt, invalid, reason, layout, receipt, stamp))
        else:
            self.samples[topic].append((stamp or receipt, invalid, reason))

    def subset_duplicates(self, clock):
        # Two disjoint arm commands can legitimately share a capture tick.
        index = 5 if clock == 'header' else 4
        samples = [s for s in self.samples[self.subset_topic] if s[index] is not None]
        previous, seen, duplicates = None, set(), 0
        for sample in sorted(samples, key=lambda s: s[index]):
            stamp, layout = sample[index], sample[3]
            if stamp != previous:
                previous, seen = stamp, set()
            elif not layout or not seen or seen.intersection(layout):
                duplicates += 1
            seen.update(layout)
        return duplicates

    def _subset_report(self, samples, start, end, fps, limit):
        # Walk the source and grid once. A newer write updates only its own axes.
        samples.sort(key=lambda sample: sample[0])
        latest = {name: (None, 'no_prior_message') for name in self.names}
        gaps, issues, examples = [], [], []
        gap_count = issue_count = grid_count = bad_count = 0
        index = 0

        def record_gap(axis, before, after):
            nonlocal gap_count
            if after - before > JOINT_MAX_AGE_NS:
                gap_count += 1
                if not limit or len(gaps) < limit:
                    gaps.append(dict(axis=axis, before_ns=before, after_ns=after, gap_ns=after-before))

        # A final pass consumes source messages after the last epoch grid tick.
        for grid_ns in chain(epoch_grid(start, end, fps), (None,)):
            while index < len(samples) and (grid_ns is None or samples[index][0] <= grid_ns):
                ns, invalid, reason, layout, _, _ = samples[index]
                index += 1
                if reason:
                    issue_count += 1
                    if not limit or len(issues) < limit:
                        issues.append(dict(source_ns=ns, axes=invalid, reason=reason))
                uncertain = reason in ('invalid_joint_message', 'unexpected_schema_or_encoding')
                for axis in (self.names if uncertain else layout):
                    if axis in latest:
                        previous, _ = latest[axis]
                        record_gap(axis, start if previous is None else previous, ns)
                        latest[axis] = (ns, reason if axis in invalid else None)
            if grid_ns is None:
                break
            grid_count += 1
            bad = {}
            for axis, (stamp, why) in latest.items():
                if stamp is not None and grid_ns - stamp > JOINT_MAX_AGE_NS:
                    why = 'stale'
                if why:
                    bad[axis] = dict(source_ns=stamp, reason=why)
            if bad:
                bad_count += 1
                if not limit or len(examples) < limit:
                    examples.append(dict(grid_ns=grid_ns, axes=list(bad), by_axis=bad))

        missing = []
        for axis, (stamp, _) in latest.items():
            if stamp is None:
                missing.append(axis)
            else:
                record_gap(axis, stamp, end)
        duplicates = self.subset_duplicates('header')
        return dict(result='FAIL' if missing or gap_count or issue_count or bad_count or duplicates else 'PASS',
                    source_messages=len(samples), source_gap_count=gap_count,
                    source_gap_examples=gaps, missing_axes=missing,
                    duplicate_axis_stamps=duplicates, invalid_source_messages=issue_count,
                    invalid_source_examples=issues, grid_count=grid_count,
                    invalid_grid_count=bad_count, invalid_grid_examples=examples)

    def report(self, window, fps, limit):
        result = {'fps': fps, 'max_source_age_ns': JOINT_MAX_AGE_NS, 'axes': self.names, 'topics': {}}
        failures = []
        if not window:
            return {**result, 'result': 'FAIL'}, ['required body: no capture time bounds']
        start, end = window['window_start_ns'], window['stop_requested_ns']
        for topic, samples in self.samples.items():
            if topic == self.subset_topic:
                report = self._subset_report(samples, start, end, fps, limit)
                result['topics'][topic] = report
                if report['result'] == 'FAIL':
                    failures.append(f'required body {topic}: missing axes={report["missing_axes"]}, '
                                    f'axis gaps >30ms={report["source_gap_count"]}, '
                                    f'duplicate axis stamps={report["duplicate_axis_stamps"]}, '
                                    f'invalid messages={report["invalid_source_messages"]}, '
                                    f'invalid grid samples={report["invalid_grid_count"]}/{report["grid_count"]}')
                continue
            samples.sort(key=lambda item: item[0])
            stamps = [s[0] for s in samples]
            gaps = [(a,b) for a,b in zip(stamps,stamps[1:]) if b-a > JOINT_MAX_AGE_NS]
            partial = [(ns,names,reason) for ns,names,reason in samples if reason]
            cap = slice(None, limit or None)
            grid_count = invalid_count = 0
            examples = []
            for ns in epoch_grid(start,end,fps):
                grid_count += 1
                i = bisect.bisect_right(stamps, ns)-1
                if i < 0:
                    reason, stamp, axes = 'no_prior_message', None, self.names
                elif ns-stamps[i] > JOINT_MAX_AGE_NS:
                    reason, stamp, axes = 'stale', stamps[i], self.names
                else:
                    stamp, axes, reason = samples[i]
                if reason:
                    invalid_count += 1
                    if not limit or len(examples)<limit:
                        examples.append(dict(grid_ns=ns,source_ns=stamp,axes=axes,reason=reason))
            failed = not samples or bool(gaps or partial or invalid_count)
            result['topics'][topic] = {
                'result': 'FAIL' if failed else 'PASS',
                'source_messages':len(samples),
                'source_gap_count':len(gaps),
                'source_gap_examples':[dict(before_ns=a,after_ns=b,gap_ns=b-a) for a,b in gaps[cap]],
                'invalid_source_messages':len(partial),
                'invalid_source_examples':[dict(source_ns=ns,axes=names,reason=why) for ns,names,why in partial[cap]],
                'grid_count':grid_count, 'invalid_grid_count':invalid_count, 'invalid_grid_examples':examples,
            }
            if failed:
                failures.append(f'required body {topic}: source messages={len(samples)}, source gaps >30ms={len(gaps)}, '
                                f'incomplete source messages={len(partial)}, invalid grid samples={invalid_count}/{grid_count}')
        result['result'] = 'FAIL' if failures else 'PASS'
        return result, failures
