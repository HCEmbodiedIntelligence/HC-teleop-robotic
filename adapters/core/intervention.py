"""Existing VR adapter's semantic clutch and relative intervention reference.

All wire types are existing ROS standard types. No device button is interpreted
by the ownership manager, and no untagged pose can become an intervention target.
"""
import collections
from contextlib import nullcontext
import inspect
import json
import math
import threading
import time
import uuid

from middleware.core.control.control_ownership import ControlToken
from middleware.core.protocol import is_sequence_newer, observed_grip_axis
from .arm_teleop_math import binary_trigger_state, grip_target


class ClutchInput:
    def __init__(self, control):
        self.side = control.get('takeover_clutch_side', 'right')
        self.axis = ('trigger', 'grip')[int(control.get('clutch_axis', 1))]
        self.threshold = float(control.get('clutch_threshold', .55))
        self.release_threshold = float(control.get('clutch_release_threshold', self.threshold-.05))
        self.pressed = False
        self.sequence = -1
        self.source_time = -math.inf

    def sample(self, value, *, required_sides=('left', 'right')):
        sequence, source_time = value['sequence'], value['vr_timestamp']
        if (type(sequence) is not int or not 0 <= sequence <= 0xffffffff
                or type(source_time) not in (int, float) or not math.isfinite(source_time)):
            raise ValueError('invalid VR input sequence or timestamp')
        if ((self.sequence >= 0 and not is_sequence_newer(sequence, self.sequence))
                or source_time <= self.source_time):
            return None
        self.sequence, self.source_time = sequence, source_time
        try:
            axis = value['inputs'][self.side][self.axis]
            # The gateway reports head loss only once; every later manual
            # sample must remain invalid until head tracking recovers.
            valid = (value.get('protocol_version', 0) >= 2 and
                     value['tracking']['head'] is True and
                     type(axis) in (float, int) and math.isfinite(axis) and 0 <= axis <= 1)
            sides = tuple(dict.fromkeys((*required_sides, self.side)))
            for side in sides:
                pose = value['poses'][side]
                xyz, quat = pose['position'], pose['quaternion']
                valid &= (value['tracking'][side] is True and len(xyz) == 3 and len(quat) == 4 and
                          all(math.isfinite(float(v)) for v in xyz+quat) and sum(v*v for v in quat) > .1)
            if valid:
                self.pressed = axis >= (self.release_threshold if self.pressed else self.threshold)
            return bool(valid), self.pressed
        except (KeyError, TypeError, ValueError):
            return False, self.pressed


class RelativeGrip:
    """A new grant anchors a relative trigger without changing the hand's target."""
    def __init__(self, grip, positions, trigger, settings):
        self.grip = grip
        self.positions = positions
        spans = [closed - opened for opened, closed in zip(grip.opened, grip.closed)]
        # Project the actual starting posture onto the calibrated open-to-close travel.
        self.fraction = sum((q - opened) * span for q, opened, span in zip(
            positions, grip.opened, spans)) / sum(span * span for span in spans)
        self.last_trigger = trigger
        self.zone = grip_target(self.fraction, None, settings)
        self.target = None

    def advance(self, trigger, settings, step):
        fraction = max(0., min(1., self.fraction + (trigger - self.last_trigger)))
        reached_endpoint = fraction != self.fraction and fraction in (0., 1.)
        self.fraction, self.last_trigger = fraction, trigger
        zone = grip_target(fraction, self.zone, settings)
        if zone != self.zone or reached_endpoint:
            self.target = self.zone = zone
        if self.target is None:
            return None
        endpoint = self.grip.closed if self.target else self.grip.opened
        self.positions = [max(q-step, min(q+step, goal)) for q, goal in zip(self.positions, endpoint)]
        return [self.target, *self.positions]


class InterventionTeleop:
    def __init__(self, node):
        from std_msgs.msg import Header, String
        from sensor_msgs.msg import JointState
        from geometry_msgs.msg import PoseArray
        self.node = node
        self.instance = uuid.uuid4().hex
        self.input_instance = uuid.uuid4().hex
        self.input_sequence = 0
        self.input = ClutchInput(node.control)
        self.trigger_axis = int(node.config['grippers']['trigger_axis'])
        self.active, self.granted, self.valid = False, False, False
        self.token = None
        self.phase = ''
        self.ack_error = ''
        self.permit_stamp = 0
        self.cutoff = 0
        self.permit_time = -math.inf
        self.last_input = -math.inf
        self._pause_held = self._resume_held = self._resume_armed = False
        self.grippers = {}
        self.triggers = {}
        self.grip_targets = {}
        self.ack_pub = node.create_publisher(String, '/status/control/ack', 100)
        self.input_pub = node.create_publisher(String, '/events/teleop/clutch', 100)
        if node.backend == 'v23':
            self.record_action_pose = node.create_publisher(PoseArray, '/internal/recording/action/ee_poses', 10)
        self.pose_pub = node.create_publisher(PoseArray, '/internal/vr/owned_poses', 1)
        self.aux_pub = node.create_publisher(JointState, '/internal/vr/aux_joint_targets', 1)
        self.owned_pub = node.create_publisher(JointState, '/internal/control/joint_targets', 10)
        node.create_subscription(Header, '/control/motion/permit', self.permit, 1)
        self.home_pub = node.create_publisher(JointState, '/internal/vr/owned_home', 1)
        node.create_subscription(Header, '/internal/vr/home_request', self.home_request, 1)
        node.create_timer(.05, self.heartbeat)
        self._String = String
        self._hand_lock = threading.Lock()
        self.hand_feedback = {}
        self.hand_commands = {}
        self._raw_hand_feedback = collections.deque(maxlen=4)
        self._raw_hand_commands = {}
        self.last_hand_step = 0.0
        self.relative_grips = {}
        hand_sub_node = getattr(node, '_aux_node', None) or node
        if node.backend == 'v23' or node.motion_grips:
            try:
                from rclpy.node import Node as _RclpyNode
                from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
                hand_latest_qos = QoSProfile(
                    depth=1,
                    history=HistoryPolicy.KEEP_LAST,
                    reliability=ReliabilityPolicy.BEST_EFFORT,
                )
                create_sub = getattr(hand_sub_node, 'create_subscription', None)
                supports_raw = isinstance(hand_sub_node, _RclpyNode) and (
                    getattr(create_sub, '__func__', None) is _RclpyNode.create_subscription
                    or any(
                        param.kind == inspect.Parameter.VAR_KEYWORD or param.name == 'raw'
                        for param in inspect.signature(create_sub).parameters.values()
                    )
                )
                sub_kwargs = {'raw': True} if supports_raw else {}
            except ImportError:
                from rclpy.qos import qos_profile_sensor_data
                hand_latest_qos = qos_profile_sensor_data
                sub_kwargs = {}
            if not node.config['grippers'].get('feedback_in_joint_state', False):
                hand_sub_node.create_subscription(
                    JointState, '/observation/hands/joint_states', self.hands, hand_latest_qos, **sub_kwargs
                )
            for side in (node.grip_controllers if node.backend == 'v23' else node.motion_grips):
                topic = node.config['grippers'][side]['finger_topic']
                hand_sub_node.create_subscription(
                    JointState,
                    topic,
                    lambda msg, side=side: self.hand_command(msg, side),
                    hand_latest_qos,
                    **sub_kwargs,
                )

    @staticmethod
    def _unpack_joint_message(message):
        if isinstance(message, (bytes, bytearray, memoryview)):
            from middleware.core.recording.capture_window import header_stamp_ns
            from middleware.core.recording.recording_cdr import read_joint_state
            raw = message if isinstance(message, bytes) else bytes(message)
            try:
                fields = read_joint_state(raw)
            except ValueError:
                return None
            stamp = header_stamp_ns(raw, 'sensor_msgs/msg/JointState') or 0
            return stamp, fields.name, fields.position
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        return stamp, message.name, message.position

    def _apply_hand_command_locked(self, side, stamp, names, positions, reference_clock_ns):
        if (len(names) != len(positions) or len(set(names)) != len(names)
                or not all(math.isfinite(v) for v in positions)
                or not -.05 <= (reference_clock_ns - stamp)*1e-9 <= .25):
            return
        allowed_names = self.node.config['grippers'][side]['finger_joint_names']
        for name, value in zip(names, positions):
            if (name in allowed_names or
                    name in {'gripper', 'gripper_bin'}) and (
                    stamp > self.hand_commands.get(name, (0, 0))[1]):
                self.hand_commands[name] = (value, stamp)

    def _apply_hands_locked(self, stamp, names, positions, seen_mono, reference_clock_ns):
        if (len(names) != len(positions) or len(set(names)) != len(names)
                or not all(math.isfinite(v) for v in positions)
                or not -.05 <= (reference_clock_ns - stamp)*1e-9 <= .25):
            return
        seen = seen_mono
        if self.node.backend == 'motion':
            seen -= max(0., (reference_clock_ns - stamp)*1e-9)
        self.hand_feedback.update({name: (q, seen) for name, q in zip(names, positions)})

    def _materialize_raw_hands_locked(self):
        raw_fb = getattr(self, '_raw_hand_feedback', None)
        while raw_fb:
            raw_bytes, arrival_mono, arrival_clock_ns = raw_fb.popleft()
            unpacked = self._unpack_joint_message(raw_bytes)
            if unpacked is not None:
                self._apply_hands_locked(*unpacked, arrival_mono, arrival_clock_ns)
        raw_cmd = getattr(self, '_raw_hand_commands', None)
        if raw_cmd:
            for side, (raw_bytes, arrival_clock_ns) in list(raw_cmd.items()):
                unpacked = self._unpack_joint_message(raw_bytes)
                if unpacked is not None:
                    self._apply_hand_command_locked(side, *unpacked, arrival_clock_ns)
            raw_cmd.clear()

    def hand_command(self, message, side):
        """Remember the last final setpoint for a bounded X1 hand handover."""
        if isinstance(message, (bytes, bytearray, memoryview)):
            if len(message) < 24:
                return
            now_clock_ns = self.node.get_clock().now().nanoseconds
            raw_bytes = message if isinstance(message, bytes) else bytes(message)
            with (getattr(self, '_hand_lock', None) or nullcontext()):
                self._raw_hand_commands[side] = (raw_bytes, now_clock_ns)
            return
        unpacked = self._unpack_joint_message(message)
        if unpacked is None:
            return
        now_clock_ns = self.node.get_clock().now().nanoseconds
        with (getattr(self, '_hand_lock', None) or nullcontext()):
            self._apply_hand_command_locked(side, *unpacked, now_clock_ns)

    def hands(self, message):
        if isinstance(message, (bytes, bytearray, memoryview)):
            if len(message) < 24:
                return
            now_mono = time.monotonic()
            now_clock_ns = self.node.get_clock().now().nanoseconds
            raw_bytes = message if isinstance(message, bytes) else bytes(message)
            with (getattr(self, '_hand_lock', None) or nullcontext()):
                self._raw_hand_feedback.append((raw_bytes, now_mono, now_clock_ns))
            return
        unpacked = self._unpack_joint_message(message)
        if unpacked is None:
            return
        seen = time.monotonic()
        now_clock_ns = self.node.get_clock().now().nanoseconds
        with (getattr(self, '_hand_lock', None) or nullcontext()):
            self._apply_hands_locked(*unpacked, seen, now_clock_ns)

    def _controllable_arms(self):
        arms = getattr(self.node, 'arms', None)
        if not isinstance(arms, dict):
            return []
        check = getattr(self.node, 'is_arm_control_enabled', None)
        if not callable(check):
            return list(arms.items())
        return [
            (side, arm)
            for side, arm in arms.items()
            if check(side)
        ]

    def observe(self, payload):
        String = getattr(self, '_String', None)
        if String is None:
            from std_msgs.msg import String
        try:
            value = payload if isinstance(payload, dict) else json.loads(payload)
            if not isinstance(value, dict):
                raise ValueError('invalid /vrdata envelope')
            stamp = value['hc_received_ns']
            if type(stamp) is not int or stamp <= 0:
                raise ValueError('invalid HC reception timestamp')
            if time.monotonic()-self.last_input > .3 and float(value['vr_timestamp']) < self.input.source_time:
                self.input = ClutchInput(self.node.control)
                self.input_instance = uuid.uuid4().hex
                self.granted = False
                self._pause_held = self._resume_held = self._resume_armed = False
            req_sides = tuple(side for side, _ in self._controllable_arms()) or ('left', 'right')
            sample = self.input.sample(value, required_sides=req_sides)
            if sample is None:
                return
            age = self.node.get_clock().now().nanoseconds-stamp
            self.valid = sample[0] and -50_000_000 <= age <= 300_000_000
            buttons = value['inputs']['right']
            held, pressed = buttons.get('held_mask', 0), buttons.get('pressed_mask', 0)
            valid_buttons = (type(held) is int and type(pressed) is int
                             and 0 <= held <= 0x7ff and 0 <= pressed <= 0x7ff)
            pause = resume = False
            if self.valid and valid_buttons:
                # A must be released before arming; B may stop on first input.
                # Treat repeated pressed bits as held until a release sample.
                a, b = bool((held | pressed) & 1), bool((held | pressed) & 2)
                pause = b and not self._pause_held
                resume = a and not self._resume_held and self._resume_armed and not b
                if not a:
                    self._resume_armed = True
                self._pause_held, self._resume_held = b, a
            else:
                self._resume_armed = False
            self.last_input = time.monotonic()
            self.input_sequence += 1
            self.triggers = {}
            if self.valid:
                for side in ('left', 'right'):
                    trigger = observed_grip_axis(value, side, self.trigger_axis)
                    if trigger is not None:
                        self.triggers[side] = trigger
            self.input_pub.publish(String(data=json.dumps(dict(
                device_instance=self.input_instance, sequence=self.input_sequence, source_sequence=value['sequence'], stamp_ns=stamp,
                valid=self.valid, gripped=sample[1],
                right_gripper_trigger=self.triggers.get('right'),
                pause_requested=pause, resume_requested=resume))))
        except (KeyError, ValueError, TypeError):
            self.valid = False
            self._resume_armed = False

    def heartbeat(self, success=True, reason=''):
        String = getattr(self, '_String', None)
        if String is None:
            from std_msgs.msg import String
        if not success:
            self.ack_error = reason
        # Only an open grant is a lease. During revoke/HOLD the output is
        # already closed; starting capture workers must not expire a permission
        # that was never granted. During AUTO (non-VR grant), teleop owns no
        # output, so match the 1.0 s peer heartbeat window instead of 0.3 s.
        permit_limit = (
            .3
            if (self.granted or (self.token is not None and self.token.source == 'vr'))
            else 1.0
        )
        if self.active and self.phase == 'grant' and time.monotonic()-self.permit_time > permit_limit:
            self.granted = False
            self.ack_error = 'control permit timeout'
        success, reason = not self.ack_error, self.ack_error
        self.ack_pub.publish(String(data=json.dumps(dict(participant='teleop', instance=self.instance,
            stamp_ns=self.node.get_clock().now().nanoseconds,
            token=self.token.key() if self.token else '', phase=self.phase, success=success, reason=reason))))

    def permit(self, message):
        if not message.frame_id.startswith('hc1:'):
            return
        try:
            key, phase, _, peer = message.frame_id.split('#')
            token = ControlToken.from_key(key)
            stamp = message.stamp.sec*1_000_000_000+message.stamp.nanosec
            if peer != self.instance or phase not in {'revoke', 'grant', 'off'} or stamp <= self.permit_stamp:
                return
            if not -50_000_000 <= self.node.get_clock().now().nanoseconds-stamp <= 300_000_000:
                return
            if phase == 'grant' and (self.token != token or self.phase == 'off'):
                return
            changed = (token, phase) != (self.token, self.phase)
            self.permit_stamp, self.permit_time = stamp, time.monotonic()
            self.active = phase != 'off'
            if not changed:
                self.heartbeat()
                return
            self.cutoff = stamp
            self.granted = False
            from contextlib import nullcontext
            with (getattr(self.node, '_command_state_lock', None) or nullcontext()):
                self.node._release_all(send_base_zero=True)
                self.node.generic_aux_command.clear()
                self.node.homing = False
                self.node.body.target_base = None
            self.token, self.phase = token, phase
            if phase == 'grant':
                self.node.control_source = token.source
                self.node.source_feedback_pending = False
            elif phase == 'off':
                from std_msgs.msg import String
                self.node.control_source = ''
                self.node._control_source_callback(String(data='vr'))
            self.ack_error = ''
            self.grippers = {}
            self.grip_targets = {}
            self.relative_grips = {}
            if phase == 'grant' and token.source == 'vr':
                self.anchor()
                self.granted = True
            self.heartbeat()
        except (ValueError, KeyError, TypeError) as exc:
            self.heartbeat(False, str(exc))

    def anchor(self):
        node, now = self.node, time.monotonic()
        self.last_hand_step = now
        if (not self.valid or not self.input.pressed or now-self.last_input > .3 or
                now-node.joint_state_stamp > min(.2, node.control['joint_state_timeout'])):
            raise ValueError('fresh tracked controllers and measured feedback required')
        node._sync_model()
        with (getattr(self, '_hand_lock', None) or nullcontext()):
            self._materialize_raw_hands_locked()
            hand_feedback = dict(self.hand_feedback)
            hand_commands = dict(self.hand_commands)
        if node.backend == 'v23':
            for name, (q, stamp) in hand_feedback.items():
                if now-stamp <= .25:
                    node.joint_state[name] = q
        active_arms = self._controllable_arms()
        if not active_arms:
            raise ValueError('no controllable arms enabled')
        active_sides = {side for side, _ in active_arms}
        for _side, arm in active_arms:
            if arm.pose is None or now-arm.pose_stamp > min(.2, node.control['pose_timeout']):
                raise ValueError('arm tracking is stale')
            node._engage_arm(arm)
            if not arm.active:
                raise ValueError('relative arm reference unavailable')
        for side, arm in node.arms.items():
            if side not in active_sides:
                if hasattr(node, '_release_arm'):
                    node._release_arm(arm)
                else:
                    arm.active = False
                    arm.reference_vr = None
                arm.target_local = None
        # These actuators have measured feedback and a checked final routing
        # path. A hand without that capability stays held; no guessed position.
        if node.backend == 'motion':
            for side in node.motion_grips:
                self._anchor_motion_grip(side, now)
        if node.backend == 'v23' or node.robot_api.driver['kind'] == 'openarmx_hc_robot_adapter':
            for side, controller in node.grip_controllers.items():
                if node.backend == 'motion' and side in node.motion_grips:
                    continue
                cfg = node.config['grippers'][side]
                for index, name in enumerate(cfg['finger_joint_names']):
                    # Absolute control can acquire a real trigger later in the
                    # same grant. Relative control needs the trigger at handover.
                    if name not in node.joint_state or (node.backend != 'v23' and controller not in self.triggers):
                        continue
                    q = node.joint_state[name]
                    opened, closed = cfg['finger_open'][index], cfg['finger_closed'][index]
                    previous = q
                    if node.backend == 'v23' and not node.config['grippers'].get('feedback_in_joint_state', False):
                        measured = hand_feedback.get(name)
                        if not measured or now-measured[1] > .25:
                            continue
                        q = previous = measured[0]
                        # Seed the slew inside the calibrated command interval.
                        # An axis whose endpoints coincide has one legal target.
                        lo, hi = sorted((opened, closed))
                        previous = min(hi, max(lo, q))
                        sent = hand_commands.get(name)
                        if not lo <= q <= hi and sent and lo <= sent[0] <= hi:
                            age = (node.get_clock().now().nanoseconds-sent[1])*1e-9
                            if -.05 <= age <= .25:
                                previous = sent[0]
                    self.grippers[name] = [side, self.triggers.get(controller), q, previous, opened, closed]

    def _anchor_motion_grip(self, side, now):
        node = self.node
        trigger = self.triggers.get(node.grip_controllers[side])
        if trigger is None:
            return
        grip = node.motion_grips[side]
        wall = node.get_clock().now().nanoseconds
        with (getattr(self, '_hand_lock', None) or nullcontext()):
            self._materialize_raw_hands_locked()
            hand_commands = dict(self.hand_commands)
            hand_feedback = dict(self.hand_feedback)
        sent = {n: q for n, (q, ns) in hand_commands.items() if -.05 <= (wall-ns)*1e-9 <= .25}
        if node.config['grippers'].get('feedback_in_joint_state', False):
            measured = (node.joint_state if -.05 <= (wall-node.joint_state_source_ns)*1e-9 <= .25 else {})
        else:
            measured = {n: q for n, (q, seen) in hand_feedback.items() if now-seen <= .25}
        for posture in (sent, measured):
            if all(n in posture and min(a,b) <= posture[n] <= max(a,b)
                   for n,a,b in zip(grip.native_names, grip.opened, grip.closed)):
                self.relative_grips[side] = RelativeGrip(
                    grip, [posture[n] for n in grip.native_names], trigger, node.config['grippers'])
                return

    def _publish_motion_grips(self, now, step):
        from sensor_msgs.msg import JointState
        node = self.node
        for side, grip in node.motion_grips.items():
            trigger = self.triggers.get(node.grip_controllers[side])
            if trigger is None:
                continue
            if side not in self.relative_grips:
                self._anchor_motion_grip(side, now)
                continue
            positions = self.relative_grips[side].advance(trigger, node.config['grippers'], step)
            if positions is not None:
                msg = JointState(name=[grip.name, *grip.native_names], position=positions)
                msg.header.stamp = node.get_clock().now().to_msg()
                msg.header.frame_id = self.token.key()+'#'
                with (getattr(node, '_hand_publish_lock', None) or nullcontext()):
                    node.finger_pubs[side].publish(msg)

    def can_home(self):
        now = time.monotonic()
        return (self.node.backend == 'v23' and self.active and self.granted
                and self.phase == 'grant' and self.token.source == 'vr'
                and self.valid and self.input.pressed and now-self.last_input <= .3
                and now-self.permit_time <= .3 and self.node.hardware_ready)

    def home_request(self, message):
        stamp = message.stamp.sec*1_000_000_000 + message.stamp.nanosec
        if (not self.can_home() or message.frame_id != self.token.key()
                or stamp <= self.cutoff
                or not -50_000_000 <= self.node.get_clock().now().nanoseconds-stamp <= 250_000_000):
            return
        if self.node._home_allowed():
            self.node._set_generic_home_targets()

    def tick(self, now, feedback_fresh):
        """Dedicated intervention branch reuses arm mapping, holds body/base."""
        from sensor_msgs.msg import JointState
        node = self.node
        if (not self.granted or self.token is None or self.token.source != 'vr'
                or not self.valid or not self.input.pressed or not feedback_fresh or
                now-self.last_input > .3 or now-self.permit_time > .3):
            node._publish_status(now, feedback_fresh)
            return
        if node.homing and node.backend == 'v23':
            command = dict(node.joint_state)
            node._update_homing(command)
            if not node._collision_command_allowed(command, now):
                node._publish_status(now, feedback_fresh)
                return
            names = node._homing_joint_names()
            msg = JointState(name=names, position=[float(command[n]) for n in names])
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = self.token.key()+'#home'
            self.home_pub.publish(msg)
            node.last_command.update(command)
            if not node.homing:
                from .solver_rearm import SolverRearmGate
                node.solver_rearm = SolverRearmGate()
                self.anchor()
            node._publish_status(now, feedback_fresh)
            return
        active_arms = self._controllable_arms()
        if not active_arms or any(
            not arm.active or arm.reference_vr is None or arm.reference_local_ee is None
            for _side, arm in active_arms
        ):
            self.granted = False
            self.heartbeat(False, 'manual reference was revoked')
            return
        for _side, arm in active_arms:
            node._update_arm_target(arm)
        if node.backend != 'v23':
            node._publish_target_poses()
        values = {}
        if node.backend == 'v23' or node.motion_grips:
            # Use elapsed time: dropped control ticks must not slow a fresh
            # trigger indefinitely or allow a large step after a stall.
            dt = max(0., min(.05, now-self.last_hand_step))
            self.last_hand_step = now
        else:
            dt = 1./float(node.control['rate_hz'])
        grip_config = node.config['grippers']
        gripper_mode = node.backend == 'v23' and grip_config.get('hand_command_mode') == 'gripper'
        logical = node.backend == 'v23' and grip_config.get('logical_grip_targets', False)
        triggers = {hand: self.triggers[controller] for hand, controller in node.grip_controllers.items()
                    if controller in self.triggers}
        raw_triggers = dict(triggers)
        if logical:
            for side, trigger in triggers.items():
                bit = grip_target(trigger, self.grip_targets.get(side), grip_config)
                if bit is not None:
                    self.grip_targets[side] = bit
            # Only this grant's currently observed hands can issue a new
            # destination. Keep hysteresis history across a missing sample.
            triggers = {side: self.grip_targets[side] for side in triggers if side in self.grip_targets}
        step = float(grip_config['max_velocity'])*dt
        if gripper_mode:
            threshold = grip_config.get('binary_trigger_threshold', .5)
            for side, trigger in triggers.items():
                raw_val = float(max(0., min(1., raw_triggers[side])))
                bin_val = binary_trigger_state(trigger, threshold)
                values[f'{side}_gripper'] = raw_val
                values[f'{side}_gripper_bin'] = bin_val
        else:
            if node.backend == 'motion' and node.motion_grips:
                self._publish_motion_grips(now, step)
            for name, reference in self.grippers.items():
                side, trigger, initial, previous, opened, closed = reference
                if side not in triggers:
                    continue
                # X1 uses the same absolute trigger mapping as ordinary VR teleop.
                # Preserve the relative mapping on other backends.
                if node.backend == 'v23':
                    desired = opened+triggers[side]*(closed-opened)
                else:
                    desired = initial+(triggers[side]-trigger)*(closed-opened)
                desired = max(min(opened, closed), min(max(opened, closed), desired))
                reference[3] = max(previous-step, min(previous+step, desired))
                values[name] = reference[3]
            if values and node.backend == 'v23':
                auxiliary = {}
                for side in node.grip_controllers:
                    cfg = grip_config[side]
                    if side not in triggers or not set(values).intersection(cfg['finger_joint_names']):
                        continue
                    trigger = triggers[side]
                    if logical:
                        # The native targets below are rate-limited. Carry the accepted
                        # destination through the ownership gate independently of the ramp.
                        values[side + '_grip.action'] = trigger
                    if cfg.get('binary_state_joint'):
                        marker = cfg['binary_state_joint']
                        marker_counts = [
                            grip_config[s].get('binary_state_joint')
                            for s in node.grip_controllers
                        ].count(marker)
                        key = f'{side}_{marker}' if marker_counts > 1 else marker
                        values[key] = binary_trigger_state(
                            trigger, node.config['grippers'].get('binary_trigger_threshold', .5))
                    if node.config['grippers'].get('include_sim_joints', True):
                        auxiliary[cfg['sim_joint']] = node._gripper_position(side, trigger)
                if auxiliary:
                    aux = JointState(name=list(auxiliary), position=list(auxiliary.values()))
                    aux.header.stamp = node.get_clock().now().to_msg()
                    aux.header.frame_id = self.token.key()+'#'
                    self.aux_pub.publish(aux)
                    node.last_command.update(auxiliary)
        if values:
            msg = JointState(name=list(values), position=list(values.values()))
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.header.frame_id = self.token.key()+'#'
            if node.backend == 'v23':
                self.owned_pub.publish(msg)
            else:
                self.aux_pub.publish(msg)
        if node.backend == 'v23':
            node._publish_target_poses()
        node._publish_status(now, feedback_fresh)

    def poses(self, message, *, action_pose=None):
        if self.granted:
            message.header.frame_id = self.token.key()+'#'+message.header.frame_id
            self.pose_pub.publish(message)
            if action_pose is not None and self.record_action_pose.get_subscription_count():
                self.record_action_pose.publish(action_pose)
