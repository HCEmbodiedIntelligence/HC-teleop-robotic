"""Logical grasp targets sampled on the controller clock, independently of feedback."""
import time
from math import isclose


class GripTargets:
    """Updated only after native publication; the control gate serializes sampling and updates."""

    def __init__(self, groups):
        self.groups = groups
        self.markers = {group: grip.name + '.action' for group, grip in groups.items()}
        self.current = {}
        self.previous = {}

    def intent(self, group, message):
        grip = self.groups.get(group)
        if grip is None:
            return None
        values = dict(zip(message.name, message.position))
        marker = self.markers[group]
        if marker in values:
            # Manual intervention can slew the physical axes downstream of its decision.
            return grip.name, values[marker]
        for bit, endpoint in ((0., grip.opened), (1., grip.closed)):
            if all(name in values and isclose(values[name], q, rel_tol=0., abs_tol=1e-7)
                   for name, q in zip(grip.native_names, endpoint)):
                return grip.name, bit
        # A native analog/partial external command supersedes any prior binary target.
        return grip.name, None

    def sent(self, intent):
        if intent is not None:
            name, value = intent
            if value is None:
                self.current.pop(name, None)
                self.previous.pop(name, None)
            else:
                self.current[name] = value

    def reset(self):
        self.previous.clear()
        self.current.clear()

    def sample(self):
        fields = {}
        for name, value in self.current.items():
            if name in self.previous:
                fields[name + '.state'] = self.previous[name]
            fields[name + '.action'] = value
        self.previous = self.current.copy()
        return fields


class GripTargetPublisher:
    """Sample the last authorized driver publication on the controller clock."""

    def __init__(self, node, bridge, api):
        from sensor_msgs.msg import JointState
        from ..robot.robot_api import GRIP_STATES, GRIP_TARGETS

        self.node, self.bridge = node, bridge
        self.targets = bridge._grip_targets = GripTargets(api.binary_grips)
        self.publisher = node.create_publisher(JointState, GRIP_TARGETS, 10)
        self.state_publisher = node.create_publisher(JointState, GRIP_STATES, 10)
        self.state_names = tuple(grip.name for grip in api.binary_grips.values())
        self.timer = node.create_timer(1 / api.grip_sample_rate_hz, self.sample,
                                       callback_group=bridge._ownership_callback_group)

    def sample(self):
        from sensor_msgs.msg import JointState

        bridge = self.bridge
        with bridge._lock:
            if (not bridge._command_output_enabled or bridge._stop.is_set() or
                    not bridge._ready_locked(time.monotonic()) or bridge._actor_output_blocked()):
                self.targets.reset()
            stamp = self.node.get_clock().now().to_msg()
            fields = self.targets.sample()
        if self.state_publisher.get_subscription_count():
            names = [name for name in self.state_names if name + '.state' in fields]
            state = JointState(name=names, position=[fields[name + '.state'] for name in names])
            state.header.stamp = stamp
            self.state_publisher.publish(state)
        if self.publisher.get_subscription_count():
            msg = JointState(name=list(fields), position=list(fields.values()))
            msg.header.stamp = stamp
            self.publisher.publish(msg)
