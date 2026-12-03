#!/usr/bin/env python3
"""Replay selected public Servo events from an ordinary HC MCAP as an external program."""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
for path in (ROOT, ROOT / '.deps'):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from geometry_msgs.msg import PoseStamped
from mcap.reader import make_reader
import rclpy
from rclpy.duration import Duration
from rclpy.qos import QoSProfile
from rclpy.serialization import deserialize_message
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from examples.robot_api_demo import INFO_TOPIC, RobotDemo, joint_values, positive
from middleware.core.recording.public_servo import RECORDING_KEY, RECORDING_VERSION, SERVO_TYPES, public_servo_topics

CLASSES = {'servo_j': JointState, 'servo_p': PoseStamped}
OWNERSHIP = '/status/control/ownership'


def capability_key(info):
    return info.get('schema'), info.get('profile_id'), info.get('revision')


def check_joint_target(message, spec):
    positions = joint_values(message)
    if not positions.keys() <= set(spec['joint_names']):
        raise ValueError('Recorded ServoJ contains axes outside the live group')
    if spec.get('command_semantics') == 'binary_grasp':
        if (list(message.name) != spec['joint_names'] or len(positions) != 1 or
                message.position[0] not in (0., 1.) or message.velocity or message.effort):
            raise ValueError('Invalid binary hand command')
    limits = dict(zip(spec['joint_names'], spec['limits'], strict=True))
    for i, (name, q) in enumerate(positions.items()):
        bounds = limits[name]
        if ((bounds.get('lower') is not None and q < bounds['lower'] - 1e-9) or
                (bounds.get('upper') is not None and q > bounds['upper'] + 1e-9)):
            raise ValueError(f'Recorded joint position exceeds the live limit for {name}')
        for field in ('velocity', 'effort'):
            values, maximum = getattr(message, field), bounds.get(field)
            if values and maximum is not None and abs(values[i]) > maximum + 1e-9:
                raise ValueError(f'Recorded {field} exceeds the live limit for {name}')


def check_target(message, mode, spec):
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 10**9 or not (stamp.sec or stamp.nanosec):
        raise ValueError('Recorded Servo request is missing a valid source timestamp')
    if mode == 'servo_j':
        if message.header.frame_id not in ('', spec.get('base_frame')):
            raise ValueError('Unexpected public ServoJ frame')
        check_joint_target(message, spec)
    else:
        if not spec.get('tip_frame') or not spec.get('base_frame') or message.header.frame_id != spec['base_frame']:
            raise ValueError('Recorded ServoP frame does not match the public channel')
        p, q = message.pose.position, message.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            raise ValueError('Non-finite ServoP target')
        norm_sq = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
        if not math.isfinite(norm_sq) or norm_sq < 1e-24:
            raise ValueError('Recorded ServoP quaternion cannot be normalized')


class EventSource:
    def __init__(self, stream, live):
        self.reader = make_reader(stream, validate_crcs=True)
        metadata = [m.metadata for m in self.reader.iter_metadata() if m.name == 'hc_teleop.session']
        if len(metadata) != 1:
            raise ValueError('Expected one HC capture identity')
        meta = metadata[0]
        if (meta.get(RECORDING_KEY) != RECORDING_VERSION or
                any(meta.get(k) for k in ('capture_mode', 'capture_snapshot', 'capture_snapshots'))):
            raise ValueError('Expected an ordinary capture with selected public Servo events')
        recorded = json.loads(meta.get('robot_api_info') or '{}')
        self.identity = capability_key(live)
        if (not all(self.identity) or live['schema'] != 'hc-robot-api/v1' or
                capability_key(recorded) != self.identity or meta.get('profile_id') != live['profile_id']):
            raise ValueError('Capture and live public profile/revision differ')
        recorded_topics, live_topics = public_servo_topics(recorded), public_servo_topics(live)
        self.channels = {}
        self.feedback_axes = set()
        self.right_hand = False
        summary = self.reader.get_summary()
        # HC finalizes an indexed MCAP. The summary lets us reject unknown Servo
        # groups before sending and avoid repeated camera decoding during playback.
        if summary is None:
            raise ValueError('Expected a finalized HC MCAP index')
        for index, ch in summary.channels.items():
            parts = ch.topic.split('/')
            if parts[1:3] != ['control', 'motion'] or parts[-1] not in CLASSES:
                continue
            if summary.statistics and not summary.statistics.channel_message_counts.get(index):
                continue
            group, mode = parts[-2:]
            kind = SERVO_TYPES[mode]
            if (live_topics.get(ch.topic) != kind or recorded_topics.get(ch.topic) != kind
                    or ch.message_encoding != 'cdr' or ch.schema_id not in summary.schemas
                    or summary.schemas[ch.schema_id].name != kind):
                raise ValueError(f'Unsupported or mistyped recorded public channel {ch.topic}')
            spec, old = live['groups'][group], recorded['groups'][group]
            if any(spec.get(k) != old.get(k) for k in ('joint_names', 'units', 'base_frame', 'tip_frame', 'command_semantics')):
                raise ValueError(f'Recorded and live group definitions differ for {group}')
            self.channels[ch.topic] = (mode, spec)
            if spec.get('command_semantics') == 'binary_grasp':
                self.right_hand |= group == 'right_hand'
            elif mode == 'servo_p':
                self.feedback_axes.update(spec['joint_names'])
        if not self.channels:
            raise ValueError('No selected public Servo channels in this capture')
        count = 0
        for _, topic, msg in self.events():
            mode, spec = self.channels[topic]
            if mode == 'servo_j' and spec.get('command_semantics') != 'binary_grasp':
                self.feedback_axes.update(msg.name)
            count += 1
        if not count:
            raise ValueError('No selected public Servo events in this capture')

    def events(self):
        for _, ch, record in self.reader.iter_messages(topics=list(self.channels)):
            mode, spec = self.channels[ch.topic]
            msg = deserialize_message(record.data, CLASSES[mode])
            check_target(msg, mode, spec)
            yield record.log_time, ch.topic, msg


def file_identity(stream):
    stat = os.fstat(stream.fileno())
    return stat.st_dev, stat.st_ino, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns


def authorization_problem(node, source):
    problem = node.gate_problem(source.feedback_axes)
    if problem:
        return problem
    permit = node.latest[node.permit_topic][0].frame_id
    if source.right_hand and permit.startswith('hc1:'):
        owner = node.latest.get(OWNERSHIP)
        if not owner or not node.recent(OWNERSHIP, .5):
            return 'Missing right-hand ownership status'
        state = json.loads(owner[0].data)
        grant = permit.partition('#')[0].split(':')
        owner_id = (state.get('controller_instance_id'), state.get('session_id'), str(state.get('epoch')))
        if (owner_id != tuple(grant[1:4]) or state.get('state') != 'AUTO'
                or state.get('right_gripper_source') != 'motion'):
            return 'Right-hand program ownership was revoked'
    return None


def replay(node, path, wait=5.0):
    live = node.discover(wait)
    with path.open('rb') as stream:
        initial_file = file_identity(stream)
        source = EventSource(stream, live)
        if source.right_hand:
            node.subscribe(String, OWNERSHIP)
        lease_ns = int(node.profile['params']['servo_lease_ms'] * 1e6)
        qos = QoSProfile(depth=10, lifespan=Duration(nanoseconds=lease_ns))
        pubs = {topic: node.create_publisher(CLASSES[mode], topic, qos)
                for topic, (mode, _) in source.channels.items()}
        try:
            node.wait_for(lambda: all(pub.get_subscription_count() for pub in pubs.values())
                          and authorization_problem(node, source) is None, wait)
            permit = node.latest[node.permit_topic][0].frame_id
            initial_info = node.latest[INFO_TOPIC][0]
            if capability_key(json.loads(initial_info.data)) != source.identity:
                raise RuntimeError('Live profile changed before replay')
            start = first = None
            sent = 0
            for stamp, topic, msg in source.events():
                if first is None:
                    first, start = stamp, time.monotonic_ns()
                due = start + stamp - first
                while True:
                    delay = due - time.monotonic_ns()
                    rclpy.spin_once(node, timeout_sec=max(0., min(.01, delay / 1e9)))
                    problem = authorization_problem(node, source)
                    if not rclpy.ok() or problem or node.latest[node.permit_topic][0].frame_id != permit:
                        raise RuntimeError(problem or 'Public program authorization changed')
                    if node.latest[INFO_TOPIC][0] is not initial_info:
                        initial_info = node.latest[INFO_TOPIC][0]
                        if capability_key(json.loads(initial_info.data)) != source.identity:
                            raise RuntimeError('Live profile changed during replay')
                    if time.monotonic_ns() >= due:
                        break
                if not pubs[topic].get_subscription_count():
                    raise RuntimeError(f'No consumer for {topic} during replay')
                if file_identity(stream) != initial_file:
                    raise RuntimeError('Capture changed after validation')
                if time.monotonic_ns() - due >= lease_ns:
                    raise RuntimeError('Recorded event missed its playback deadline')
                msg.header.stamp = node.get_clock().now().to_msg()
                pubs[topic].publish(msg)
                sent += 1
            return sent
        finally:
            for pub in pubs.values():
                node.destroy_publisher(pub)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mcap', type=Path)
    parser.add_argument('--wait', type=positive, default=5., help='discovery and initial authorization timeout, seconds')
    args = parser.parse_args()
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = RobotDemo()
    try:
        print(f'Published {replay(node, args.mcap, args.wait)} recorded public Servo events')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
