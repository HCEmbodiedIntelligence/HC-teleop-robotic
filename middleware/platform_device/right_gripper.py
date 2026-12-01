"""Optional one-way actuator boundary for a live RealMan right-hand acceptance run."""

import asyncio
from collections import OrderedDict
import math
import os
import time

RIGHT_ACTION = "/action/right_hand/joint_states"
HARDWARE_OUTPUT = "/hc_right_gripper_test/allowed_right"
JOINT_FEEDBACK = "/observation/joint_states"
READY = "/status/hardware/ready"
RIGHT_FIELDS = frozenset({"right_gripper"} | {
    "hand_" + kind + joint + "_joint"
    for kind in ("narrow", "wide") for joint in ("1", "2", "3", "_loop")
})


def output_domains(cfg):
    if "right_gripper_output" not in cfg:
        return None
    setting = cfg["right_gripper_output"]
    if not isinstance(setting, dict) or set(setting) != {"control_domain", "hardware_domain"}:
        raise ValueError("right_gripper_output requires control_domain and hardware_domain")
    control, hardware = setting["control_domain"], setting["hardware_domain"]
    if (type(control) is not int or type(hardware) is not int
            or not 200 <= control <= 232 or not 0 <= hardware <= 232 or control == hardware):
        raise ValueError("right-hand control requires distinct DDS domains and control in 200..232")
    if (cfg.get("mode") != "live" or cfg.get("video_source") != "gateway"
            or cfg.get("max_lag_ms", 100) > 100 or cfg.get("watchdog_ms", 180) > 180
            or "observation_socket" in cfg or "observation_domain" in cfg):
        raise ValueError("right-hand output requires live gateway mode within the 100/180ms budgets")
    return control, hardware


def sample_tag(sequence, native_stamp):
    return f"hc-right/{sequence}/{native_stamp.hex()}"


def right_value(msg):
    if (len(msg.name) != len(msg.position) or len(set(msg.name)) != len(msg.name)
            or "right_gripper" not in msg.name or not set(msg.name) <= RIGHT_FIELDS
            or not all(math.isfinite(v) for v in msg.position)):
        return None
    value = msg.position[msg.name.index("right_gripper")]
    return value if value in (0.0, 1.0) else None


class GrantWindow:
    """Called only on the Peer event loop, including the final publish and STOP."""

    def __init__(self, now=time.monotonic):
        self.now = now
        self.grants = OrderedDict()
        self.previous = None
        self.writes = 0

    def accept(self, tag, deadline, allowed):
        while self.grants and (len(self.grants) >= 64 or next(iter(self.grants.values()))[0] <= self.now()):
            self.grants.popitem(last=False)
        self.grants[tag] = (deadline, allowed)

    def deliver(self, msg, publish):
        tag = msg.header.frame_id
        grant = self.grants.get(tag)
        if grant is None:
            return
        value = right_value(msg)
        if value is None or self.now() >= grant[0] or not grant[1]():
            return
        # Consume this and all older samples. A delayed result cannot undo a new target.
        while self.grants.popitem(last=False)[0] != tag:
            pass
        if self.previous is None:
            self.previous = value  # Arming or reconnecting never moves the hand.
            return
        if value != self.previous and self.now() < grant[0] and grant[1]():
            if publish(msg, lambda: self.now() < grant[0] and grant[1]()) is not False:
                self.previous = value
                self.writes += 1

    def stop(self):
        self.grants.clear()
        self.previous = None


class RightGripperBridge:
    """DDS domain separation. Hardware side has one actuator publisher and no services."""

    def __init__(self, control_domain, hardware_domain, on_action):
        if control_domain == hardware_domain or not 200 <= control_domain <= 232:
            raise ValueError("right-hand source must be an isolated control domain")
        self.domains = (control_domain, hardware_domain)
        self.on_action = on_action
        self.contexts, self.nodes, self.executors = [], [], []
        self.spin = self.publisher = None
        self.ready_at = self.feedback_at = float("-inf")

    async def open(self):
        if os.environ.get("ROS_LOCALHOST_ONLY") != "1":
            raise ValueError("right-hand bridge requires localhost-only DDS")
        from rclpy.context import Context
        from rclpy.node import Node
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool

        try:
            for domain, name in zip(self.domains, ("hc_right_grip_control", "hc_right_grip_output")):
                context = Context()
                context.init(args=[], domain_id=domain)
                self.contexts.append(context)
                node = Node(name, context=context, use_global_arguments=False,
                            enable_rosout=False, start_parameter_services=False)
                self.nodes.append(node)
                ex = SingleThreadedExecutor(context=context)
                ex.add_node(node)
                self.executors.append(ex)
            control, hardware = self.nodes
            ready_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher = hardware.create_publisher(JointState, HARDWARE_OUTPUT, 1)
            self.joint_type = JointState
            feedback = control.create_publisher(JointState, JOINT_FEEDBACK, 1)
            ready = control.create_publisher(Bool, READY, ready_qos)

            def state(message):
                self.feedback_at = time.monotonic()
                feedback.publish(message)

            def availability(message):
                self.ready_at = time.monotonic() if message.data else float("-inf")
                ready.publish(message)

            hardware.create_subscription(JointState, JOINT_FEEDBACK, state, qos_profile_sensor_data)
            hardware.create_subscription(Bool, READY, availability, ready_qos)
            control.create_subscription(JointState, RIGHT_ACTION, self.on_action, 1)
            self.spin = asyncio.create_task(self.pump())
        except BaseException:
            await self.close()
            raise

    async def pump(self):
        while True:
            for ex in self.executors:
                for _ in range(3):
                    ex.spin_once(timeout_sec=0)
            await asyncio.sleep(0.002)

    def fresh(self):
        return (self.spin is not None and not self.spin.done()
                and time.monotonic() - min(self.ready_at, self.feedback_at) < 0.25)

    def publish_right(self, source, still_valid):
        value = right_value(source)
        if value is None or not self.fresh():
            return False
        hardware = self.nodes[1]
        readers = hardware.get_subscriptions_info_by_topic(HARDWARE_OUTPUT)
        if len(readers) != 1 or hardware.count_publishers(HARDWARE_OUTPUT) != 1:
            return False
        # Humble Fast DDS may label an endpoint UNKNOWN while still exposing the
        # full participant/node graph. Match the sole reader through its node.
        try:
            topics = dict(hardware.get_subscriber_names_and_types_by_node("hc_realman_driver", "/"))
        except RuntimeError:
            return False
        if topics.get(HARDWARE_OUTPUT) != ["sensor_msgs/msg/JointState"]:
            return False
        out = self.joint_type(name=["right_gripper"], position=[value])
        out.header.stamp = source.header.stamp
        if not still_valid() or not self.fresh():
            return False
        self.publisher.publish(out)
        return True

    async def close(self):
        if self.spin:
            self.spin.cancel()
            await asyncio.gather(self.spin, return_exceptions=True)
        for ex in self.executors:
            ex.shutdown()
        for node in self.nodes:
            node.destroy_node()
        for ctx in self.contexts:
            if ctx.ok():
                ctx.shutdown()
        self.executors.clear()
        self.nodes.clear()
        self.contexts.clear()

if __name__ == "__main__":
    import json
    import sys

    with open(sys.argv[1], encoding="utf-8") as stream:
        selected = output_domains(json.load(stream))
    if selected:
        print(selected[0])
