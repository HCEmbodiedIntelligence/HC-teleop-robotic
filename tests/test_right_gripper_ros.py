"""End-to-end DDS checks with a fake driver on localhost-only domains 221 and 222."""

import asyncio
import importlib.util
import os
import time
import unittest
from unittest.mock import patch

from middleware.platform_device.right_gripper import (
    GrantWindow, HARDWARE_OUTPUT, JOINT_FEEDBACK, READY, RIGHT_ACTION, RightGripperBridge,
)


@unittest.skipUnless(importlib.util.find_spec("rclpy"), "requires a sourced ROS installation")
class RightGripperRosTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool

        env = patch.dict(os.environ, ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="221")
        env.start()
        self.addCleanup(env.stop)
        self.executors = []
        nodes = []
        for domain, name in ((221, "right_grip_test_control"), (222, "hc_realman_driver")):
            context = Context()
            context.init(args=[], domain_id=domain)
            self.addCleanup(context.shutdown)
            node = Node(name, context=context, use_global_arguments=False,
                        enable_rosout=False, start_parameter_services=False)
            self.addCleanup(node.destroy_node)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            self.addCleanup(executor.shutdown)
            self.executors.append(executor)
            nodes.append(node)
        self.control, self.hardware = nodes
        self.window = GrantWindow()
        self.seen, self.written, self.observations, self.readiness = [], [], [], []

        def on_action(message):
            self.seen.append(message)
            self.window.deliver(message, self.bridge.publish_right)

        self.bridge = RightGripperBridge(221, 222, on_action)
        await self.bridge.open()
        self.addAsyncCleanup(self.bridge.close)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.action_pub = self.control.create_publisher(JointState, RIGHT_ACTION, 1)
        self.control.create_subscription(JointState, JOINT_FEEDBACK, self.observations.append, 1)
        self.control.create_subscription(Bool, READY, self.readiness.append, latched)
        self.hardware.create_subscription(JointState, HARDWARE_OUTPUT, self.written.append, 1)
        self.ready_pub = self.hardware.create_publisher(Bool, READY, latched)
        self.state_pub = self.hardware.create_publisher(JointState, JOINT_FEEDBACK, 1)
        self.ready = Bool(data=True)
        self.state = JointState(name=["right_gripper", "arm_state"], position=[0.4, -0.3],
                                velocity=[0.02, 0.04], effort=[1.3, 2.4])
        self.state.header.frame_id = "fixture-state"
        self.state.header.stamp.sec = 13
        self.send_feedback = True
        self.next_feedback = 0.0
        self.JointState = JointState
        await self.until(lambda: self.action_pub.get_subscription_count() == 1
                         and self.bridge.publisher.get_subscription_count() == 1
                         and self.observations and self.readiness)

    async def until(self, predicate, timeout=3):
        until = time.monotonic() + timeout
        while not predicate():
            now = time.monotonic()
            if now >= until:
                self.fail("DDS fixture timed out waiting for discovery or message receipt")
            if self.send_feedback and now >= self.next_feedback:
                self.state_pub.publish(self.state)
                self.ready_pub.publish(self.ready)
                self.next_feedback = now + 0.035
            for ex in self.executors:
                ex.spin_once(timeout_sec=0)
            await asyncio.sleep(0.003)

    async def action(self, tag, position, *, joint="right_gripper"):
        msg = self.JointState(name=["hand_narrow1_joint", joint], position=[-0.5, position])
        msg.header.frame_id = tag
        msg.header.stamp.sec = 31
        msg.header.stamp.nanosec = len(self.seen) + 1
        count = len(self.seen)
        self.action_pub.publish(msg)
        await self.until(lambda: len(self.seen) > count)
        self.assertEqual(self.seen[-1], msg)
        return msg

    def grant(self, tag, duration=2):
        self.window.accept(tag, time.monotonic() + duration, lambda: True)

    async def test_feedback_and_only_granted_right_edges_cross_domains(self):
        self.assertEqual(self.observations[-1], self.state)
        self.assertEqual(self.readiness[-1], self.ready)
        publishers = dict(self.hardware.get_publisher_names_and_types_by_node("hc_right_grip_output", "/"))
        self.assertEqual(set(publishers) - {"/parameter_events"}, {HARDWARE_OUTPUT})
        subscriptions = dict(self.hardware.get_subscriber_names_and_types_by_node("hc_right_grip_output", "/"))
        self.assertEqual(set(subscriptions) - {"/parameter_events"}, {JOINT_FEEDBACK, READY})

        await self.until(lambda: ("hc_realman_driver", "/") in self.bridge.nodes[1].get_node_names_and_namespaces())
        await self.until(lambda: (HARDWARE_OUTPUT, ["sensor_msgs/msg/JointState"]) in self.bridge.nodes[1].get_subscriber_names_and_types_by_node("hc_realman_driver", "/"))
        self.grant("baseline")
        await self.action("baseline", 0.0)
        await self.action("no-grant", 1.0)
        self.grant("expired", duration=-1)
        await self.action("expired", 1.0)
        self.grant("wrong-joint")
        await self.action("wrong-joint", 1.0, joint="left_gripper")
        self.assertEqual(self.window.writes, 0)
        self.grant("open")
        source = await self.action("open", 1.0)
        self.assertEqual(self.window.writes, 1)
        await self.until(lambda: len(self.written) == 1)
        self.assertEqual(self.written[0].name, ["right_gripper"])
        self.assertEqual(list(self.written[0].position), [1.0])
        self.assertEqual(self.written[0].header.stamp, source.header.stamp)
        await self.action("open", 0.0)  # A consumed sample cannot be replayed.
        self.grant("same")
        await self.action("same", 1.0)
        self.grant("pending")
        self.window.stop()
        await self.action("pending", 0.0)
        self.grant("rearm")
        await self.action("rearm", 1.0)
        self.assertEqual(self.window.writes, 1)

        # Lose feedback, then exclude a competing publisher through discovery.
        self.send_feedback = False
        await self.until(lambda: not self.bridge.fresh())
        self.grant("stale")
        await self.action("stale", 0.0)
        self.send_feedback = True
        await self.until(self.bridge.fresh)
        extra = self.hardware.create_publisher(self.JointState, HARDWARE_OUTPUT, 1)
        await self.until(lambda: self.bridge.nodes[1].count_publishers(HARDWARE_OUTPUT) == 2)
        self.grant("competing")
        await self.action("competing", 0.0)
        self.assertEqual(self.window.writes, 1)
        self.hardware.destroy_publisher(extra)
        await self.until(lambda: self.bridge.nodes[1].count_publishers(HARDWARE_OUTPUT) == 1)
        self.grant("closed")
        await self.action("closed", 0.0)
        await self.until(lambda: len(self.written) == 2)
        self.assertEqual([list(m.position) for m in self.written], [[1.0], [0.0]])
        self.assertEqual(self.window.writes, 2)


if __name__ == "__main__":
    unittest.main()
