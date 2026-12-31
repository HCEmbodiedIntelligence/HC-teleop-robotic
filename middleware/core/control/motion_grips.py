"""Route profile-defined Motion grippers through the same HC authority gate as the arms."""
from dataclasses import dataclass
from functools import partial
import math

from .grip_targets import GripTargetPublisher
from .servo_recording import ServoJRecording


@dataclass
class MotionGripPublication:
    """A calibrated driver payload bound to one source packet in the command queue."""
    group: str
    publisher: object
    target: object
    intent: tuple

    def __call__(self, _source):
        self.publisher.publish(self.target)


class MotionGrips:
    def __init__(self, node, clock_node, bridge, api):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState

        self.bridge, self.api = bridge, api
        self.groups = api.binary_grips
        self.native_names = {group: frozenset(grip.native_names) for group, grip in self.groups.items()}
        self.by_topic = {}
        self.publishers = {}
        self.subscriptions = []
        self.sampler = GripTargetPublisher(clock_node, bridge, api)
        self.recording = ServoJRecording(node, {g: api.servo_j_endpoints[g] for g in self.groups})
        command_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        for group, grip in self.groups.items():
            side = group.removesuffix('_hand')
            topic = api.teleop['grippers'][side]['finger_topic']
            if topic in self.by_topic:
                raise ValueError(f'duplicate gripper driver topic: {topic}')
            self.by_topic[topic] = group
            self.publishers[group] = node.create_publisher(JointState, topic, 10)
            for source, endpoint in (('motion', api.servo_j_endpoints[group]),
                                     ('vr', f'/internal/vr/{group}/grip_target')):
                # The hand executor cannot be woken by an arm executor releasing
                # a shared mutually exclusive group. Serialize hands locally.
                self.subscriptions.append(node.create_subscription(
                    JointState, endpoint, partial(self.receive, source, group), command_qos,
                    callback_group=bridge._hand_command_callback_group))
        bridge.register_hand_channels(group.removesuffix('_hand') for group in self.groups)

    def receive(self, source, group, message):
        from sensor_msgs.msg import JointState

        grip = self.groups[group]
        bridge = self.bridge
        with bridge._lock:
            token = bridge.ownership.token if bridge.ownership.active else None
            if token is not None and (token.source != source or not bridge.ownership.allows(token)):
                return
            manual = token is not None and source == 'vr'
            if source == 'vr' and message.header.frame_id != (token.key()+'#' if manual else ''):
                return
        expected = (grip.name, *grip.native_names) if manual else (grip.name,)
        if (tuple(message.name) != expected or len(message.position) != len(expected)
                or message.velocity or message.effort or message.position[0] not in (0., 1.)):
            return
        bit = message.position[0]
        if manual:
            positions = tuple(message.position[1:])
            if not all(math.isfinite(q) and min(a,b)-1e-9 <= q <= max(a,b)+1e-9
                       for q,a,b in zip(positions, grip.opened, grip.closed)):
                return
            positions += (bit,) if grip.marker else ()
        else:
            positions = grip.encode(bit)
        target = JointState(name=list(grip.command_names), position=list(positions))
        target.header.stamp = message.header.stamp
        command = MotionGripPublication(group, self.publishers[group], target, (grip.name, bit))
        bridge.forward_live_command(source, message, command, token, transfer=True)

    def record_selected(self, publication):
        from sensor_msgs.msg import JointState

        name, bit = publication.intent
        self.recording.publish(publication.group, JointState(header=publication.target.header,
                                                             name=[name], position=[bit]))

    def note_model_command(self, model):
        # A public JointState can address physical finger axes as well as the body.
        # Partial or intermediate native positions supersede the previous logical bit.
        for group, names in self.native_names.items():
            if not names.isdisjoint(model.name):
                self.sampler.targets.sent(self.sampler.targets.intent(group, model))

    def replay(self, group, message):
        """Accept calibrated historical native commands, preserving analog values and unknown bits."""
        grip = self.groups[group]
        cfg = self.api.teleop['grippers'][group.removesuffix('_hand')]
        names = tuple(message.name)
        configured = tuple(cfg['finger_joint_names'])
        layouts = (grip.native_names, grip.command_names, configured,
                   configured + ((grip.marker,) if grip.marker else ()))
        if (names not in layouts or len(names) != len(message.position) or message.velocity or message.effort
                or not all(math.isfinite(value) for value in message.position)):
            return False
        values = dict(zip(names, message.position))
        if (grip.marker in values and values[grip.marker] not in (0., 1.)) or any(
                not min(a,b)-1e-9 <= values[name] <= max(a,b)+1e-9
                for name,a,b in zip(configured, cfg['finger_open'], cfg['finger_closed']) if name in values):
            return False
        # A recorded MANUAL target can already request close while the native
        # fingers are still slewing from the open endpoint.
        intent = ((grip.name, values[grip.marker]) if grip.marker in values
                  else self.sampler.targets.intent(group, message))
        self.publishers[group].publish(message)
        self.sampler.targets.sent(intent)
        return True
