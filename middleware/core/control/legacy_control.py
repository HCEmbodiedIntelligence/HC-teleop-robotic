"""X1 model-name topics selected by the existing HC ownership gate.

The own gateway remains the only publisher on /hc_teleop command inputs.
Selected targets use the existing /action hardware adapter; no Motion API is
called here. Feedback and safety checks also apply when recording is disabled.
"""
import math
from collections import Counter
from pathlib import Path
import time
from types import SimpleNamespace
from xml.etree import ElementTree

import yaml

from ..robot.action_hold import profile_action_joints
from ..robot.binary_grip import configured_grippers


class _SideHandPublisher:
    """Route side-ambiguous ['gripper', 'gripper_bin'] commands without guessing."""

    def __init__(self, control, side):
        self._control = control
        self.hand_side = side
        self.publisher = control.hand_pubs[side]

    def __call__(self, message):
        self._control.publish_hand(self.hand_side, message)


class LegacyTopicControl:
    FEEDBACK_MAX_AGE_S = .25

    def __init__(self, node, bridge, output, *, feedback_node=None, hand_node=None):
        from sensor_msgs.msg import JointState
        from rclpy.qos import QoSProfile, HistoryPolicy, ReliabilityPolicy, qos_profile_sensor_data
        from adapters.core.collision_safety import ModelCollisionGuard

        self.node, self.bridge, self.output = node, bridge, output
        from .control_clock import ControlClock
        self._clock = ControlClock(node.get_clock())
        from rclpy.publisher import Publisher
        from rclpy.serialization import serialize_message
        from ..recording.recording_cdr import serialize_joint_state

        def _serialize_joint_state(message):
            if isinstance(message, JointState):
                stamp = message.header.stamp
                return serialize_joint_state(
                    stamp.sec,
                    stamp.nanosec,
                    message.header.frame_id,
                    message.name,
                    message.position,
                    message.velocity,
                    message.effort,
                )
            return bytes(serialize_message(message))

        self._publisher_type, self._serialize_message = Publisher, _serialize_joint_state
        profile = Path(bridge.config['legacy_control_profile'])
        self.teleop = yaml.safe_load((profile/'arm_teleop.yaml').read_text())
        self.settings = bridge.config.get('intervention', {})
        self.max_age = self.FEEDBACK_MAX_AGE_S
        self.arm_velocity = float(self.settings.get('max_arm_velocity_rad_s', .25))
        self.arm_acceleration = float(self.settings.get('max_arm_acceleration_rad_s2', 3.0))
        self.max_error = float(self.settings.get('max_target_error_rad', .30))
        self.first_point_jump = float(self.settings.get('first_point_jump_rad', max(self.max_error, .50)))
        if not all(
            math.isfinite(x) and x > 0
            for x in (self.arm_velocity, self.arm_acceleration, self.max_error, self.first_point_jump)
        ):
            raise ValueError('legacy velocity, acceleration, first-point jump and target error must be finite and positive')
        self.arms = tuple(n for side in ('right', 'left') for n in self.teleop['arms'][side]['joint_names'])
        layout = self.teleop['control'].get('arm_command_layout')
        self.driver_arm_groups = ()
        if layout == 'dual_arm':
            self.driver_arm_groups = (self.arms,)
        elif layout == 'single_arm':
            self.driver_arm_groups = tuple(tuple(self.teleop['arms'][side]['joint_names']) for side in ('right', 'left'))
        self.hold_epoch = None
        self.waist = tuple(self.teleop['body']['waist_joint_names'])
        self.feedback_order = self.arms + self.waist
        self.home_joints = self.feedback_order + tuple(self.teleop['body'].get('neck_joint_names', []))
        physical_grippers = configured_grippers(self.teleop['grippers'])
        self.gripper_mode = self.teleop['grippers'].get('hand_command_mode') == 'gripper'
        self.hands = {side: tuple(cfg['finger_joint_names']) for side, cfg in physical_grippers.items()}
        bridge.register_hand_channels(self.hands)
        self.hand_names = set().union(*map(set, self.hands.values()))
        self.hand_feedback_names = {side: tuple(self.teleop['grippers'][side].get('feedback_joint_names', names))
                                    for side, names in self.hands.items()}
        self.right_gripper = physical_grippers.get('right')
        self.right_gripper_commands = {}
        self.right_gripper_position = None
        self.sim_joints = {self.teleop['grippers'][side]['sim_joint'] for side in self.hands
                           if self.teleop['grippers'].get('include_sim_joints', True) and self.teleop['grippers'][side].get('sim_joint')}
        self.binary_state_joints = {
            side: str(self.teleop['grippers'][side]['binary_state_joint'])
            for side in self.hands
            if self.teleop['grippers'][side].get('binary_state_joint')
        }
        self.binary_marker_names = set(self.binary_state_joints.values())
        binary_counts = Counter(self.binary_state_joints.values())
        self.shared_binary_markers = {
            f'{side}_{marker}': (side, marker)
            for side, marker in self.binary_state_joints.items()
            if binary_counts[marker] > 1
        }
        # Physical controlled action schema (shared across all current & future models).
        self.arm_fields = profile_action_joints(self.teleop)
        self.model_only_joints = (
            set(self.teleop['robot']['initial_joints'])
            - set(self.home_joints)
            - self.sim_joints
        )
        self.positions, self.sample_ns, self.received, self.speeds = {}, {}, {}, {}
        self.last_command_stamp, self.last_command, self.command_time = {}, {}, {}
        self.generation = None
        self.last_rejection = ''
        self.recent_rejection = ''
        self.diagnostics = Counter()
        self.last_rejection_ns = 0
        self.last_clip = {}
        self.last_arm_publish_time = None
        self.arm_publish_gap_max_ms = 0.0
        urdf = (profile/self.teleop['robot']['urdf_path']).resolve()
        self.limits = {}
        for joint in ElementTree.parse(urdf).getroot().findall('joint'):
            if joint.attrib['type'] == 'fixed':
                continue
            limit = joint.find('limit')
            self.limits[joint.attrib['name']] = ((-math.inf, math.inf) if joint.attrib['type'] == 'continuous'
                else (float(limit.attrib['lower']), float(limit.attrib['upper'])))
        for side, names in self.hands.items():
            cfg = self.teleop['grippers'][side]
            explicit_limits = cfg.get('finger_joint_limits') or ()
            for idx, (name, opened, closed) in enumerate(zip(names, cfg['finger_open'], cfg['finger_closed'])):
                lo, hi = min(opened, closed), max(opened, closed)
                if idx < len(explicit_limits) and isinstance(explicit_limits[idx], (list, tuple)) and len(explicit_limits[idx]) == 2:
                    exp_a, exp_b = float(explicit_limits[idx][0]), float(explicit_limits[idx][1])
                    lo = min(lo, exp_a, exp_b)
                    hi = max(hi, exp_a, exp_b)
                self.limits[name] = (lo, hi)
        self.collision = None
        node.get_logger().info('[control-limits] '+str(dict(
            arm_velocity_rad_s=self.arm_velocity,
            arm_acceleration_rad_s2=self.arm_acceleration,
            first_point_jump_rad=self.first_point_jump,
            target_error_rad=self.max_error,
            feedback_command_max_age_s=self.max_age,
            hand_velocity_rad_s=self.teleop['grippers']['max_velocity'])))
        if self.teleop['control'].get('collision_avoidance_enabled', True):
            self.collision = ModelCollisionGuard(SimpleNamespace(urdf_path=urdf, teleop=self.teleop,
                groups={'arms': self.arms, 'waist': self.waist}))
        hand_receiver = hand_node if hand_node is not None else node
        hand_group = (bridge._hand_command_callback_group if hand_node is not None
                      else bridge._command_callback_group)
        self.hand_pubs = {s: hand_receiver.create_publisher(JointState, self.teleop['grippers'][s]['finger_topic'], 10)
                          for s in self.hands}
        self.hand_publishers = {s: _SideHandPublisher(self, s) for s in self.hands}
        self.subscriptions = []
        # Each of these private topics carries only one target channel. The
        # shared owned-target topic intentionally retains its separate depth 10.
        actor_target_qos = (QoSProfile(depth=8, history=HistoryPolicy.KEEP_LAST,
                            reliability=ReliabilityPolicy.BEST_EFFORT)
                            if bridge._control_actor_mode else None)
        def subscribe(kind, topic, callback, qos=qos_profile_sensor_data, *, hand=False):
            receiver = hand_receiver if hand else node
            if bridge._control_actor_mode:
                callback = bridge._timed_callback('legacy:'+topic, callback)
                if qos is qos_profile_sensor_data:
                    qos = actor_target_qos
            self.subscriptions.append(receiver.create_subscription(kind, topic, callback, qos,
                callback_group=hand_group if hand else bridge._command_callback_group))
        # Feedback and authority must keep draining while command preparation
        # runs. Their existing bridge lock still serializes state and final send.
        receiver = feedback_node or node
        feedback_group = (bridge._ownership_callback_group if feedback_node is not None
                          else bridge._command_callback_group)
        self.servo_j = None
        if bridge.config.get('servo_j_profile'):
            from .servo_j import ProfileServoJ
            self.servo_j = ProfileServoJ(node, self, bridge.config['servo_j_profile'], receiver)
        feedback_topics = [('/observation/joint_states', self.state)]
        # Owned VR producers use the same internal name even in a legacy-only
        # deployment that exposes no public ServoJ endpoints.
        self.grip_action_markers = ({side: side + '_grip.action' for side in self.hands}
                                    if self.teleop['grippers'].get('logical_grip_targets',
                                        bool(self.servo_j and self.servo_j.api.binary_grips)) else {})
        self.state_fields = self.limits.keys() - self.hand_names
        if self.teleop['grippers'].get('feedback_in_joint_state', False):
            self.state_fields = self.limits.keys()
        else:
            feedback_topics.append(('/observation/hands/joint_states', self.hand_state))
        for topic, callback in feedback_topics:
            self.subscriptions.append(receiver.create_subscription(
                JointState, topic, (bridge._timed_callback('feedback:'+topic, callback)
                                    if bridge._control_actor_mode else callback), qos_profile_sensor_data,
                callback_group=feedback_group))
        legacy_inputs = self.servo_j is None or self.settings.get('legacy_topics', False)
        if legacy_inputs:
            subscribe(JointState, '/hc_teleop/joint_cmd', lambda msg: self.program(msg, 'arms'))
        hand_fields = {side: self.hand_fields(side) for side in self.hands}
        for side in self.hands:
            if legacy_inputs:
                subscribe(JointState, '/hc_teleop/joint_cmd_finger_'+side,
                      lambda msg, side=side: self.program(msg, side), hand=True)
            fields = hand_fields[side]
            publish_target = self.hand_publishers[side] if self.gripper_mode else self.publish_selected
            subscribe(JointState, f'/control/vr/{side}_hand/joint_states',
                      lambda msg, fields=fields, publish_target=publish_target: self.bridge.forward_live_command(
                          'vr',
                          msg if tuple(msg.name) == fields else self.select(msg, fields),
                          publish_target),
                      hand=True)

    def hand_fields(self, side):
        if self.gripper_mode:
            return ('gripper', 'gripper_bin')
        marker = self.teleop['grippers'][side].get('binary_state_joint')
        return self.hands[side] + ((marker,) if marker else ())

    def send_right_gripper(self, trigger, stamp_ns, token):
        """Route the right trigger through the normal slew and final hand gate."""
        from sensor_msgs.msg import JointState
        cfg = self.right_gripper
        if cfg is None:
            return
        if self.gripper_mode:
            threshold = float(self.teleop['grippers'].get('binary_trigger_threshold', .5))
            clipped = float(max(0.0, min(1.0, trigger)))
            target = JointState(
                name=['gripper', 'gripper_bin'],
                position=[clipped, float(clipped >= threshold)],
            )
            target.header.stamp.sec, target.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
            self.bridge.forward_live_command('vr', target, self.hand_publishers['right'], token)
            return
        target = JointState(name=list(self.hand_fields('right')), position=[
            opened + trigger * (closed-opened)
            for opened, closed in zip(cfg['finger_open'], cfg['finger_closed'])
        ])
        if cfg.get('binary_state_joint'):
            target.position.append(float(trigger >= self.teleop['grippers'].get('binary_trigger_threshold', .5)))
        target.header.stamp.sec, target.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        self.bridge.forward_live_command('vr', target, self.publish_selected, token)

    def clock_now_ns(self):
        reader = getattr(self, '_clock', None)
        return reader.now_ns() if reader is not None else self.node.get_clock().now().nanoseconds

    def return_hold_valid(self, positions):
        """Recheck the fixed measured pose against the current arm envelope."""
        return self.feedback_fresh() and all(
            self.limits[name][0] <= position <= self.limits[name][1]
            and abs(position-self.positions[name]) <= self.max_error
            for name, position in positions.items()
        )

    def return_hold_message(self, positions, *, frame_id='hc-dagger/return-hold'):
        from sensor_msgs.msg import JointState
        target = JointState(name=list(self.arm_fields), position=[
            positions.get(name, math.nan) for name in self.arm_fields])
        target.header.stamp.sec, target.header.stamp.nanosec = divmod(self.clock_now_ns(), 1_000_000_000)
        target.header.frame_id = frame_id
        return target

    @staticmethod
    def stamp(message):
        return message.header.stamp.sec*1_000_000_000 + message.header.stamp.nanosec

    @staticmethod
    def values(message, *, allow_missing=False):
        if (not message.name or len(message.name) != len(message.position)
                or len(set(message.name)) != len(message.name)
                or not all(isinstance(n, str) and n for n in message.name)
                or not all(math.isfinite(v) or (allow_missing and math.isnan(v)) for v in message.position)):
            raise ValueError('invalid joint names or positions')
        return dict(zip(message.name, message.position))

    def fresh(self, names, *, now=None, wall_ns=None):
        # Empty hand-only feedback requirements need no ROS clock lookup.
        if not names:
            return True
        now = time.monotonic() if now is None else now
        wall = self.clock_now_ns() if wall_ns is None else wall_ns
        return all(n in self.positions and now-self.received[n] <= self.max_age
                   and -.05 <= (wall-self.sample_ns[n])*1e-9 <= self.max_age for n in names)

    def feedback_fresh(self):
        return self.fresh(self.feedback_order)

    def handover_ready(self):
        return self.feedback_fresh() and all(n in self.speeds and abs(self.speeds[n]) <= .02 for n in self.arms)

    def update_state(self, message, allowed):
        # Generated-message traversal and validation must not hold the same
        # authority lock as the final actuator publication.
        values = self.values(message)
        stamp = self.stamp(message)
        measured_velocity = dict(zip(message.name, message.velocity)) if len(message.velocity) == len(message.name) else {}
        selected = [(name, value, measured_velocity.get(name))
                    for name, value in values.items() if name in allowed]
        with self.bridge._lock:
            # Re-read the real clock after obtaining the lock. Work prepared
            # before a scheduling pause must never make stale feedback fresh.
            now = time.monotonic()
            if not stamp or not -.05 <= (self.clock_now_ns()-stamp)*1e-9 <= self.max_age:
                raise ValueError('stale measured feedback')
            for name, value, speed in selected:
                if stamp <= self.sample_ns.get(name, 0):
                    continue
                dt = (stamp-self.sample_ns.get(name, 0))*1e-9
                if speed is None and name in self.positions and .001 <= dt <= self.max_age:
                    speed = (value-self.positions[name])/dt
                if speed is not None and math.isfinite(speed):
                    self.speeds[name] = speed
                else:
                    self.speeds.pop(name, None)
                self.positions[name], self.sample_ns[name], self.received[name] = value, stamp, now
            if allowed is self.state_fields and selected:
                self.bridge._mux_observation_joints = (dict(self.positions), now)
        return values

    def state(self, message):
        try:
            self.update_state(message, self.state_fields)
            if self.servo_j:
                self.servo_j.feedback(message, "joints")
        except (ValueError, TypeError):
            return

    def hand_state(self, message):
        try:
            self.update_state(message, self.hand_names)
            if self.servo_j:
                self.servo_j.feedback(message, "hands")
        except (ValueError, TypeError):
            return

    @staticmethod
    def target_message(message, names, positions):
        # Copy only JointState fields, without recursively reconstructing the
        # entire generated ROS object on every projection and preparation.
        target = type(message)(name=list(names), position=list(positions))
        target.header.stamp.sec = message.header.stamp.sec
        target.header.stamp.nanosec = message.header.stamp.nanosec
        target.header.frame_id = message.header.frame_id
        return target

    @staticmethod
    def select(message, names):
        indices = {name:index for index,name in enumerate(message.name)}
        selected = [n for n in names if n in indices]
        target = LegacyTopicControl.target_message(
            message, selected, [message.position[indices[n]] for n in selected])
        for field in ('velocity', 'effort'):
            source = getattr(message, field)
            if len(source) == len(message.name):
                setattr(target, field, [source[indices[n]] for n in selected])
        return target

    def _normalize_gripper_values(self, values):
        names = set(values)
        if not names or not names <= {'gripper', 'gripper_bin'}:
            raise ValueError('unsupported own command joints')
        threshold = float(self.teleop['grippers'].get('binary_trigger_threshold', .5))
        if 'gripper' in values:
            g = float(values['gripper'])
            if not 0.0 <= g <= 1.0:
                raise ValueError('gripper out of [0, 1] range')
        else:
            g = None
        if 'gripper_bin' in values:
            b = float(values['gripper_bin'])
            if b not in (0.0, 1.0):
                raise ValueError('invalid binary gripper field')
        else:
            b = None
        if g is None:
            g = b
        if b is None:
            b = float(g >= threshold)
        return g, b

    def _is_full_arm_layout(self, names, extra_allowed=frozenset()):
        name_set = set(names)
        return set(self.arm_fields).issubset(name_set) and name_set.issubset(
            set(self.arm_fields) | self.model_only_joints | set(extra_allowed)
        )

    def program(self, message, channel) -> bool:
        try:
            if channel in self.hands and self.gripper_mode:
                values = self.values(message)
                g, b = self._normalize_gripper_values(values)
                selected = self.target_message(message, ('gripper', 'gripper_bin'), (g, b))
                with self.bridge._lock:
                    self.diagnostics['program_received_'+channel] += 1
                    token = self.bridge.ownership.token if self.bridge.ownership.active else None
                    if not self.bridge.ownership.active or self.bridge.ownership.state != 'AUTO':
                        self.diagnostics['program_blocked_authority_'+channel] += 1
                        return False
                res = self.bridge.forward_live_command('motion', selected, self.hand_publishers[channel], token)
                return True if res is None else bool(res)
            values = self.values(message, allow_missing=self._is_full_arm_layout(message.name))
            names = set(values)
            fields = self.arm_fields if channel == 'arms' else self.hand_fields(channel)
            allowed = (set(fields) | self.model_only_joints) if channel == 'arms' else set(fields)
            if not names <= allowed:
                raise ValueError('unsupported own command joints')
            selected = self.select(message, [n for n in fields if n in values and not math.isnan(values[n])])
            with self.bridge._lock:
                self.diagnostics['program_received_'+channel] += 1
                token = self.bridge.ownership.token if self.bridge.ownership.active else None
                if not self.bridge.ownership.active or self.bridge.ownership.state != 'AUTO':
                    self.diagnostics['program_blocked_authority_'+channel] += 1
                    return False
            res = self.bridge.forward_live_command('motion', selected, self.publish_selected, token)
            return True if res is None else bool(res)
        except (ValueError, TypeError) as exc:
            self.reject(str(exc))
            return False

    def reject(self, reason):
        """Retain the latest rejection even if the next target succeeds."""
        with self.bridge._lock:
            self.last_rejection = reason
            self.recent_rejection = reason
            self.last_rejection_ns = self.clock_now_ns()
            self.diagnostics['rejected:'+reason.split(':', 1)[0]] += 1

    def receive_owned(self, message, token, *, frame_id=None):
        try:
            if self.gripper_mode:
                values = self.values(message, allow_missing=self._is_full_arm_layout(message.name))
                names = set(values)
                home = frame_id == 'home'
                prefixed = {f'{s}_{k}': (s, k) for s in self.hands for k in ('gripper', 'gripper_bin')}
                allowed = (
                    set(self.arm_fields) | self.model_only_joints
                    if home
                    else set(self.arm_fields) | self.model_only_joints | set(prefixed)
                )
                if token.source != 'vr':
                    return
                if not names <= allowed:
                    raise ValueError('unknown command joints')
                physical_arm = {n for n, v in values.items() if not math.isnan(v)} - self.sim_joints - self.model_only_joints
                arm_part = [n for n in message.name if n in set(self.arm_fields) and not math.isnan(values[n])]
                hand_parts = {}
                if not home:
                    for side in self.hands:
                        side_vals = {}
                        for key in ('gripper', 'gripper_bin'):
                            pname = f'{side}_{key}'
                            if pname in values and not math.isnan(values[pname]):
                                side_vals[key] = values[pname]
                        if side_vals:
                            hand_parts[side] = self._normalize_gripper_values(side_vals)
                if not (physical_arm & set(self.arm_fields)) and not hand_parts:
                    raise ValueError('command has no physical joints')
                if arm_part and (physical_arm & set(self.arm_fields)):
                    target = self.select(message, arm_part)
                    if frame_id is not None:
                        target.header.frame_id = frame_id
                    self.bridge.forward_live_command('vr', target, self.publish_selected, token)
                for side, (g, b) in hand_parts.items():
                    target = self.target_message(message, ('gripper', 'gripper_bin'), (g, b))
                    if frame_id is not None:
                        target.header.frame_id = frame_id
                    self.bridge.forward_live_command('vr', target, self.hand_publishers[side], token)
                return
            binary_names = self.binary_marker_names | set(self.shared_binary_markers)
            values = self.values(
                message,
                allow_missing=self._is_full_arm_layout(set(message.name) - binary_names),
            )
            names = set(values)
            home = frame_id == 'home'
            allowed = (
                set(self.arm_fields) | self.model_only_joints
                if home
                else set(self.arm_fields) | self.model_only_joints | self.hand_names | binary_names
            )
            markers = set(self.grip_action_markers.values()) & names
            if any(values[m] not in (0., 1.) for m in markers):
                raise ValueError('invalid logical grip target')
            if any(marker in markers and (home or not names.intersection(self.hands[side]))
                   for side, marker in self.grip_action_markers.items()):
                raise ValueError('logical grip target requires a physical hand command')
            allowed.update(markers)
            if token.source != 'vr':
                return
            if not names <= allowed:
                raise ValueError('unknown command joints')
            physical = {n for n, value in values.items() if not math.isnan(value)} - self.sim_joints - self.model_only_joints - binary_names - markers
            if not physical:
                raise ValueError('command has no physical joints')
            for marker_name in names & (self.sim_joints | binary_names):
                marker_val = values[marker_name]
                if math.isnan(marker_val):
                    continue
                if physical.intersection(self.hand_names) and not physical.intersection(self.arms):
                    if marker_val not in (0., 1.):
                        raise ValueError('invalid binary gripper field')
                elif marker_name in binary_names and marker_name not in self.sim_joints and marker_val not in (0., 1.):
                    raise ValueError('invalid binary gripper field')
            groups = (self.arm_fields,) if home else (self.arm_fields, *self.hands.values())
            for group in groups:
                # Binary hand markers also occur in the recorded arm layout.
                # They accompany a physical group; they never create an arm
                # projection of their own when only fingers are commanded.
                if not physical.intersection(group):
                    continue
                if group == self.arm_fields:
                    markers = set() if home else self.sim_joints
                    target = self.select(message, [n for n in message.name
                        if n in set(group) | markers and not math.isnan(values[n])])
                else:
                    side = next(s for s in self.hands if group == self.hands[s])
                    extra = []
                    grip_marker = self.grip_action_markers.get(side)
                    if grip_marker and grip_marker in values and not math.isnan(values[grip_marker]):
                        extra.append((grip_marker, values[grip_marker]))
                    out_names = [n for n in message.name if n in set(group) and not math.isnan(values[n])]
                    out_pos = [values[n] for n in out_names]
                    side_marker = self.binary_state_joints.get(side)
                    if side_marker:
                        prefixed = f'{side}_{side_marker}'
                        if prefixed in values and not math.isnan(values[prefixed]):
                            out_names.append(side_marker)
                            out_pos.append(values[prefixed])
                        elif side_marker in values and not math.isnan(values[side_marker]):
                            out_names.append(side_marker)
                            out_pos.append(values[side_marker])
                    for n, v in extra:
                        out_names.append(n)
                        out_pos.append(v)
                    target = self.target_message(message, out_names, out_pos)
                if frame_id is not None:
                    target.header.frame_id = frame_id
                self.bridge.forward_live_command('vr', target, self.publish_selected, token)
        except (ValueError, TypeError) as exc:
            self.reject(str(exc))

    def prepare(self, message, *, hand_side=None):
        try:
            if self.gripper_mode and hand_side in self.hands:
                original = self.values(message)
                g, b = self._normalize_gripper_values(original)
                stamp = self.stamp(message)
                with self.bridge._lock:
                    wall_ns = self.clock_now_ns()
                    if not -.05 <= (wall_ns-stamp)*1e-9 <= self.max_age:
                        raise ValueError('stale command')
                    if any(stamp <= self.last_command_stamp.get((hand_side, n), 0) for n in ('gripper', 'gripper_bin')):
                        raise ValueError('reordered command')
                    generation = self.bridge.ownership.token
                target = self.target_message(message, ('gripper', 'gripper_bin'), (g, b))
                target.velocity, target.effort = [], []
                return target, stamp, generation, hand_side
            original = self.values(message, allow_missing=self._is_full_arm_layout(message.name, self.sim_joints | self.binary_marker_names))
            # The owned sender carries its absolute decision alongside a slew-limited
            # posture. Strip it before native validation, serialization and publication.
            decision_fields = set(self.grip_action_markers.values()).intersection(original)
            for side, marker in self.grip_action_markers.items():
                if marker in decision_fields:
                    if (original.pop(marker) not in (0., 1.) or
                            not set(original) <= set(self.hand_fields(side))):
                        raise ValueError('invalid projected grip decision')
            if not set(original) <= self.limits.keys() | self.sim_joints | self.binary_marker_names | self.model_only_joints:
                raise ValueError('unknown command joints')
            values = {n:v for n,v in original.items() if not math.isnan(v)}
            model = {n:values.pop(n) for n in list(values) if n in self.model_only_joints}
            # Standard JointState includes virtual/binary gripper fields. Keep
            # them on the action topic; only physical joints enter control checks.
            labels = {n: values.pop(n) for n in list(values) if n in (self.sim_joints | self.binary_marker_names)}
            if not values:
                raise ValueError('command has no physical joints')
            hand = next((s for s in self.hands if set(values) <= set(self.hands[s])), None)
            if hand:
                allowed_hand_markers = set()
                if self.binary_state_joints.get(hand):
                    allowed_hand_markers.add(self.binary_state_joints[hand])
                sim_m = self.teleop['grippers'][hand].get('sim_joint')
                if sim_m and sim_m in self.sim_joints:
                    allowed_hand_markers.add(sim_m)
                for marker, label_val in labels.items():
                    if marker not in allowed_hand_markers or label_val not in (0., 1.):
                        raise ValueError('invalid binary gripper field')
            else:
                for side, cfg in ((s, self.teleop['grippers'][s]) for s in self.hands):
                    marker = cfg.get('sim_joint')
                    if marker not in labels:
                        continue
                    if marker not in self.sim_joints or not set(values).intersection(self.arms) or not 0 <= labels[marker] <= float(cfg['sim_closed_position']):
                        raise ValueError('invalid virtual gripper field')
                for marker in labels:
                    if marker not in self.sim_joints:
                        raise ValueError('invalid virtual gripper field')
            stamp = self.stamp(message)
            now = time.monotonic()
            with self.bridge._lock:
                wall_ns = self.clock_now_ns()
                # Hands retain the existing open-loop command path. Physical
                # feedback is mandatory for arms/body, not for finger targets.
                if not set(values) <= self.limits.keys() or not self.fresh(
                        set(values)-self.hand_names, now=now, wall_ns=wall_ns):
                    raise ValueError('required feedback missing/stale or unknown joints')
                if not -.05 <= (wall_ns-stamp)*1e-9 <= self.max_age:
                    raise ValueError('stale command')
                if any(stamp <= self.last_command_stamp.get(n, 0) for n in values):
                    raise ValueError('reordered command')
                for name, value in values.items():
                    lo, hi = self.limits[name]
                    if not lo-1e-6 <= value <= hi+1e-6:
                        raise ValueError(f'joint limit: {name} target={value:.6f} range=[{lo:.6f},{hi:.6f}]')
                generation = self.bridge.ownership.token
                active = self.bridge.ownership.active
                owner = self.bridge.ownership
                hand_override = owner.state == 'AUTO' and owner.right_gripper_source != 'motion'
                marker = (self.right_gripper or {}).get('sim_joint')
                if hand_override and hand is None and marker in labels:
                    labels.pop(marker)
                    if self.right_gripper_position is not None:
                        labels[marker] = self.right_gripper_position
                if active:
                    allowed = set(self.home_joints) | self.hand_names
                    if not set(values) <= allowed:
                        raise ValueError('body joints held during intervention')
                # Program targets have an extra measured-error/slew envelope.
                # A VR takeover keeps ordinary teleoperation targets unchanged;
                # ownership fencing must not turn it into a second trajectory
                # limiter after the normal teleoperation controller.
                if active and generation.source == 'motion':
                    hold = self.bridge._return_hold
                    for name, value in values.items():
                        if name in self.waist:
                            continue  # Preserve supplied waist commands; do not apply hand slew.
                        if name in self.arms and abs(value-self.positions[name]) > self.max_error:
                            raise ValueError(f'target too far from measured position: {name} target={value:.6f} measured={self.positions[name]:.6f} error={abs(value-self.positions[name]):.6f} limit={self.max_error:.6f}')
                        reference = self.positions[name] if name in self.arms else value
                        if (name in self.arms and hold is not None and hold.sent
                                and hold.token == generation and owner.clock() < hold.deadline_ns
                                and abs(hold.positions[name]-reference) <= self.max_error):
                            reference = hold.positions[name]
                        if owner.dagger_enabled and hand == 'right' and (
                                generation != self.generation or name not in self.last_command):
                            last = self.right_gripper_commands.get(name)
                            if last is not None and now-last[1] <= self.max_age:
                                reference = last[0]
                            elif self.fresh((name,), now=now, wall_ns=wall_ns):
                                lo, hi = self.limits[name]
                                reference = min(hi, max(lo, self.positions[name]))
                            elif hand_override or last is not None:
                                raise ValueError('right gripper seed missing or stale: '+name)
                        previous = self.last_command.get(name, reference) if generation == self.generation else reference
                        if generation == self.generation and name in self.last_command_stamp:
                            wall_dt = now - self.command_time.get(name, now - .01)
                            stamp_dt = (stamp - self.last_command_stamp[name]) * 1e-9
                            dt = min(.05, max(.001, wall_dt, stamp_dt))
                        else:
                            dt = .01
                        speed = self.arm_velocity if name in self.arms else float(self.teleop['grippers']['max_velocity'])
                        values[name] = min(previous+speed*dt, max(previous-speed*dt, value))
                        if abs(values[name]-value) > 1e-9:
                            self.diagnostics['arm_velocity_clipped' if name in self.arms else 'hand_velocity_clipped'] += 1
                            self.last_clip = dict(joint=name, requested=value, sent=values[name],
                                delta_rad=value-values[name], limit_rad_s=speed, dt_s=dt,
                                stamp_ns=wall_ns)
                needs_collision = bool(self.collision and set(values) & set(self.arms))
                measured = dict(self.positions) if needs_collision else None
            if needs_collision:
                if not self.feedback_fresh():
                    raise ValueError('collision check requires fresh body feedback')
                allowed, collision, _ = self.collision.check(measured, values)
                if not allowed:
                    raise ValueError('collision check refused: '+str(collision))
            if (
                not self.driver_arm_groups
                and getattr(message.header, 'frame_id', '') != 'home'
                and self._is_full_arm_layout(message.name, self.sim_joints | self.binary_marker_names)
                and set(values).intersection(self.arms)
                and not set(self.arms).issubset(values)
            ):
                raise ValueError('invalid joint names or positions')
            values.update(labels)
            if not active:
                values.update(model)
            names = self.arm_fields if active and set(values).intersection(self.arms) else message.name
            if decision_fields:
                names = [name for name in names if name not in decision_fields]
            if self.driver_arm_groups and any(n in values for n in self.arms):
                names = tuple(n for group in self.driver_arm_groups if any(j in values for j in group) for n in group)
            target = self.target_message(message, names, [values.get(n, math.nan) for n in names])
            # A rate-limited position target must not carry the original speed.
            target.velocity, target.effort = [], []
            return target, stamp, generation
        except (ValueError, TypeError) as exc:
            self.reject(str(exc))
            return None

    def commit(self, prepared, *, intervention=False):
        if len(prepared) == 4:
            target, stamp, generation, hand_side = prepared
        else:
            target, stamp, generation = prepared
            hand_side = None
        if self.gripper_mode and hand_side in self.hands:
            now, wall_ns = time.monotonic(), self.clock_now_ns()
            if (generation != self.bridge.ownership.token
                    or not -.05 <= (wall_ns-stamp)*1e-9 <= self.max_age
                    or any(stamp <= self.last_command_stamp.get((hand_side, n), 0) for n in target.name)):
                self.reject('commit freshness or authority changed')
                return False
            epoch = self.bridge._output_epoch
            if generation != self.generation or epoch != self.hold_epoch:
                self.last_command.clear()
                self.command_time.clear()
            self.generation, self.hold_epoch = generation, epoch
            for n, v in zip(target.name, target.position):
                key = (hand_side, n)
                self.last_command_stamp[key] = stamp
                self.last_command[key] = v
                self.command_time[key] = now
            self.last_rejection = ''
            self.diagnostics['accepted_hands'] += 1
            return True
        physical = {n for n,v in zip(target.name, target.position) if math.isfinite(v)} - self.sim_joints - self.binary_marker_names - self.model_only_joints
        # Final validation still samples the real ROS clock afresh; never
        # reuse the preparation timestamp across collision/authority work.
        now, wall_ns = time.monotonic(), self.clock_now_ns()
        # Fill only the axes required by this hardware driver, under the same
        # lock as publication so concurrent single-arm streams cannot overwrite each other.
        missing = [i for i, q in enumerate(target.position) if math.isnan(q)] if self.driver_arm_groups else ()
        required = physical - self.hand_names
        if missing:
            required.update(target.name[i] for i in missing)
        if (not self.fresh(required, now=now, wall_ns=wall_ns)
                or generation != self.bridge.ownership.token
                or not -.05 <= (wall_ns-stamp)*1e-9 <= self.max_age
                or any(stamp <= self.last_command_stamp.get(n, 0) for n in physical)):
            self.reject('commit freshness or authority changed')
            return False
        epoch = self.bridge._output_epoch
        if generation != self.generation or epoch != self.hold_epoch:
            self.last_command.clear()
            self.command_time.clear()
        self.generation, self.hold_epoch = generation, epoch
        for i in missing:
            name = target.name[i]
            target.position[i] = (self.last_command[name] if now-self.command_time.get(name, -math.inf) <= self.max_age
                                  else self.positions[name])
        self.last_command_stamp.update(dict.fromkeys(physical, stamp))
        self.last_command.update((n, v) for n, v in zip(target.name, target.position) if n in physical)
        self.command_time.update(dict.fromkeys(physical, time.monotonic()))
        channel = 'arms' if set(target.name) & set(self.arms) else 'hands'
        self.last_rejection = ''
        self.diagnostics['accepted_'+channel] += 1
        return True

    def prepare_publication(self, message, publish):
        """Freeze CDR outside the gate; the original DDS send stays inside it.

        Only native publishers owned by this router are optimized. A caller's
        custom publication callback retains its existing message contract.
        Complete commands can be serialized before entering the publication lock.
        """
        if self.driver_arm_groups and any(math.isnan(q) for q in message.position):
            # commit() merges disjoint commands immediately before the DDS send.
            return publish, None
        track_arm = False
        side_bound = None
        if isinstance(publish, _SideHandPublisher):
            publisher = publish.publisher
            side_bound = publish.hand_side
        elif publish == self.output.publish:
            publisher = self.output
        elif publish == self.publish_selected:
            publisher, track_arm = self._select_publisher(message)
        else:
            return publish, None
        if (not isinstance(publisher, self._publisher_type) or
                not isinstance(message, publisher.msg_type)):
            return publish, None
        raw = self._serialize_message(message)
        def send(target):
            publisher.publish(raw)
            if track_arm:
                self._arm_published()
            elif side_bound == 'right' or publisher is self.hand_pubs.get('right'):
                self._right_gripper_published(target)
        return send, raw

    def publish_hand(self, side, message):
        self.hand_pubs[side].publish(message)
        if side == 'right':
            self._right_gripper_published(message)

    def _select_publisher(self, message):
        names = {n for n,v in zip(message.name, message.position) if math.isfinite(v)} - self.sim_joints - self.binary_marker_names - self.model_only_joints
        for side, group in self.hands.items():
            if names <= set(group):
                return self.hand_pubs[side], False
        return self.output, True

    def publish_selected(self, message):
        publisher, track_arm = self._select_publisher(message)
        publisher.publish(message)
        if track_arm:
            self._arm_published()
        elif publisher is self.hand_pubs.get('right'):
            self._right_gripper_published(message)

    def _right_gripper_published(self, message):
        """Keep a published hand seed across changes of the arm owner."""
        now = time.monotonic()
        if self.gripper_mode:
            values = dict(zip(message.name, message.position))
            for key in ('gripper', 'gripper_bin'):
                if key in values:
                    self.right_gripper_commands[('right', key)] = (values[key], now)
            closure = values.get('gripper_bin', values.get('gripper'))
            if closure is not None and self.right_gripper and self.right_gripper.get('sim_closed_position') is not None:
                self.right_gripper_position = float(max(0.0, min(1.0, closure))) * self.right_gripper['sim_closed_position']
            return
        right = self.hands['right']
        self.right_gripper_commands.update((name, (value, now))
            for name, value in zip(message.name, message.position) if name in right)
        fractions = [(self.right_gripper_commands[name][0]-opened)/(closed-opened)
            for name, opened, closed in zip(right, self.right_gripper['finger_open'],
                                             self.right_gripper['finger_closed'])
            if closed != opened and name in self.right_gripper_commands]
        if fractions and self.right_gripper.get('sim_closed_position') is not None:
            closure = min(1., max(0., sorted(fractions)[len(fractions)//2]))
            self.right_gripper_position = closure * self.right_gripper['sim_closed_position']

    def _arm_published(self):
        now = time.monotonic()
        if self.last_arm_publish_time is not None:
            self.arm_publish_gap_max_ms = max(self.arm_publish_gap_max_ms,
                (now-self.last_arm_publish_time)*1000)
        self.last_arm_publish_time = now
        self.diagnostics['published_arms'] += 1

    def status(self, *, wall_ns=None):
        now = time.monotonic()
        wall = self.clock_now_ns() if wall_ns is None else wall_ns
        timing = {}
        for name in self.feedback_order:
            if name not in self.positions:
                timing[name] = dict(missing=True)
                continue
            timing[name] = dict(receive_age_ms=(now-self.received[name])*1000,
                                source_age_ms=(wall-self.sample_ns[name])/1e6)
        return dict(mode='legacy_topics', last_rejection=self.last_rejection,
                    recent_rejection=self.recent_rejection,
                    last_rejection_ns=self.last_rejection_ns,
                    diagnostics=dict(self.diagnostics), last_clip=dict(self.last_clip),
                    limits=dict(arm_velocity_rad_s=self.arm_velocity, target_error_rad=self.max_error,
                        feedback_command_max_age_s=self.max_age, hand_velocity_rad_s=self.teleop['grippers']['max_velocity']),
                    # This is an observational snapshot under bridge._lock.
                    # Reuse the clock sampled before that final-send lock;
                    # feedback_fresh()/fresh() defaults would read ROS clocks
                    # again while holding it. Actuator commit still samples a
                    # new clock and independently enforces the same limits.
                    feedback_ready=self.fresh(self.feedback_order, now=now, wall_ns=wall),
                    feedback_timing_ms=timing,
                    hands_ready={side:self.fresh(names, now=now, wall_ns=wall)
                                 for side,names in self.hand_feedback_names.items()})

    def close(self):
        self._clock.close()
        if self.collision:
            self.collision.close()
