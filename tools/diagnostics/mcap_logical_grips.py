"""Inspect the recorded open-loop hand target sampler, without consulting physical feedback."""
from bisect import bisect_right
from collections import Counter
import json

from middleware.core.recording.recording_cdr import read_joint_state
from middleware.core.recording.recording_time import JOINT_MAX_AGE_NS, epoch_grid


class LogicalGrips:
    def __init__(self, metadata):
        session = metadata['hc_teleop.session']
        info = json.loads(session['robot_api_info'])
        recording = info['recording']
        self.hands = {}
        for name in recording['hands']:
            group = info['groups'][name]
            if group.get('command_semantics') == 'binary_grasp':
                axis, = group['joint_names']
                if axis in self.hands.values():
                    raise ValueError('duplicate logical grip axis')
                self.hands[name] = axis
        self.topic = recording['grip_targets']['topic'] if self.hands else None
        if self.hands and not self.topic:
            raise ValueError('missing logical grip source')
        self.samples = []

    def observe(self, kind, encoding, stamp, receipt, raw):
        fields = {}
        reason = None
        if not stamp:
            reason = 'missing_source_stamp'
        elif kind != 'sensor_msgs/msg/JointState' or encoding != 'cdr':
            reason = 'unexpected_schema_or_encoding'
        else:
            try:
                message = read_joint_state(raw)
                if len(set(message.name)) != len(message.name) or len(message.name) != len(message.position):
                    raise ValueError('invalid joint layout')
                fields = dict(zip(message.name, message.position))
            except ValueError:
                reason = 'invalid_joint_message'
        # Receipt localizes invalid headers only; that sample remains invalid.
        self.samples.append((stamp or receipt, fields, reason))

    def report(self, window, fps, limit):
        report = dict(topic=self.topic, fps=fps, max_source_age_ns=JOINT_MAX_AGE_NS, hands={},
                      state_semantics='previous sampled published target', source_messages=len(self.samples))
        if not self.hands:
            return {**report,'result':'SKIP','reason':'no configured binary recording hands'}, []
        if not window:
            return {**report,'result':'FAIL'}, ['logical grips: no capture time bounds']
        failures = []
        out_of_order = sum(a[0] >= b[0] for a,b in zip(self.samples,self.samples[1:]))
        self.samples.sort(key=lambda row: row[0])
        stamps = [s[0] for s in self.samples]
        gaps = [(a,b) for a,b in zip(stamps,stamps[1:]) if b-a > JOINT_MAX_AGE_NS]
        report['nonincreasing_source_stamps'] = out_of_order
        report['source_gap_count'] = len(gaps)
        report['source_gap_examples'] = [dict(before_ns=a,after_ns=b,gap_ns=b-a) for a,b in gaps[:limit or None]]
        if out_of_order or gaps:
            failures.append(f'logical grip timing: nonincreasing={out_of_order}, source gaps >30ms={len(gaps)}')
        for group, axis in self.hands.items():
            prior = None
            previous_stamp = None
            rows = []
            times = []
            actions = Counter()
            warmups = []
            source_issues = []
            for ns, fields, reason in self.samples:
                if previous_stamp is not None and ns-previous_stamp > JOINT_MAX_AGE_NS:
                    prior = None
                action = fields.get(axis+'.action')
                state = fields.get(axis+'.state')
                warm = False
                if reason is None:
                    if action is None:
                        reason = 'missing_action'
                    elif action not in (0,1):
                        reason = 'nonbinary_action'
                    elif state is None and prior is None:
                        warm = True
                    elif state is None:
                        reason = 'missing_state'
                    elif state not in (0,1):
                        reason = 'nonbinary_state'
                    elif prior is not None and state != prior:
                        reason = 'state_differs_from_previous_action'
                if reason:
                    source_issues.append(dict(source_ns=ns,reason=reason))
                if warm:
                    warmups.append(ns)
                if action in (0,1):
                    actions[int(action)] += 1
                    if prior is not None and action != prior:
                        times.append(dict(source_ns=ns,old=int(prior),new=int(action)))
                prior = action if action in (0,1) else None
                previous_stamp = ns
                rows.append((reason,warm))
            grid_count = warm_grids = invalid_grids = 0
            examples = []
            for ns in epoch_grid(window['window_start_ns'], window['stop_requested_ns'], fps):
                grid_count += 1
                i = bisect_right(stamps, ns)-1
                why = None
                if i < 0:
                    why = 'no_prior_message'
                elif ns-stamps[i] > JOINT_MAX_AGE_NS:
                    why = 'stale'
                else:
                    why, warm = rows[i]
                    warm_grids += int(warm)
                if why:
                    invalid_grids += 1
                    if not limit or len(examples) < limit:
                        examples.append(dict(grid_ns=ns,source_ns=stamps[i] if i>=0 else None,reason=why))
            if not rows or invalid_grids or source_issues:
                failures.append(f'logical grip {group} ({axis}): source messages={len(rows)}, '
                                f'invalid source messages={len(source_issues)}, invalid grids={invalid_grids}/{grid_count}')
            report['hands'][group] = dict(axis=axis, logical_action_counts=dict(actions),
                action_transition_count=len(times), action_transitions=times[:limit or None],
                startup_action_without_previous_state_count=len(warmups), startup_source_examples=warmups[:limit or None],
                invalid_source_messages=len(source_issues), invalid_source_examples=source_issues[:limit or None],
                grid_count=grid_count, startup_grid_count=warm_grids, invalid_grid_count=invalid_grids,
                invalid_grid_examples=examples)
        report['result'] = 'FAIL' if failures else 'PASS'
        return report,failures
