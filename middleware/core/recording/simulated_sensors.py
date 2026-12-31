"""Recording-only simulated observations. No ROS publishers or actuator commands."""
import math
import time
from pathlib import Path

import yaml

FRAME_ID = 'simulated__left_and_right_hands'
SIDES = ('left', 'right')
TIMEOUT_NS = 250_000_000
FUTURE_NS = 5_000_000
JOINTS = ('thumb_roll', 'thumb_abad', 'thumb_mcp', 'index_abad', 'index_pip',
          'middle_pip', 'ring_abad', 'ring_pip', 'pinky_abad', 'pinky_pip')


class SimHand:
    def __init__(self, side, config):
        self.names = tuple(config['finger_joint_names'])
        self.opened = tuple(map(float, config['finger_open']))
        self.closed = tuple(map(float, config['finger_closed']))
        self.limits = tuple(sorted(map(float, pair)) for pair in config['finger_joint_limits'])
        expected = {side[0].upper() + '_' + k + '_joint' for k in JOINTS}
        if (config['finger_topic'] != f'/action/{side}_hand/joint_states'
                or set(self.names) != expected
                or any(len(seq) != 10 for seq in (self.names, self.opened, self.closed, self.limits))
                or not all(len(pair) == 2 and all(map(math.isfinite, pair)) for pair in self.limits)
                or not self.valid(self.opened) or not self.valid(self.closed)
                or self.opened == self.closed):
            raise ValueError(f'invalid {side} X1 hand profile')
        self.axis = tuple(b - a for a, b in zip(self.opened, self.closed))
        self.norm2 = sum(v*v for v in self.axis)
        self.accepted = self.rejected = self.non_open = 0
        self.last_valid_ns = None
        self.clear()

    def valid(self, values):
        return all(math.isfinite(v) and low-1e-6 <= v <= high+1e-6
                   for v, (low, high) in zip(values, self.limits))

    def closure(self, values):
        dot = sum((v-a)*d for v, a, d in zip(values, self.opened, self.axis))
        return max(0., min(1., dot/self.norm2))

    def clear(self):
        self.values = self.opened
        self.deadline = None

    def receive(self, msg, wall_ns, mono_ns):
        # Invalid input on either side must immediately discard only that side.
        self.clear()
        if msg is not None:
            s = msg.header.stamp
            age = wall_ns - (s.sec * 1_000_000_000 + s.nanosec)
            names = set(msg.name)
            if (s.sec > 0 and 0 <= s.nanosec < 1_000_000_000
                    and -FUTURE_NS <= age < TIMEOUT_NS
                    and len(names) == len(msg.name) == len(msg.position)
                    and names - {'gripper_bin'} == set(self.names)):
                data = dict(zip(msg.name, msg.position))
                values = tuple(float(data[name]) for name in self.names)
                if self.valid(values):
                    self.values = values
                    self.deadline = mono_ns + TIMEOUT_NS - max(age, 0)
                    self.accepted += 1
                    self.last_valid_ns = mono_ns - max(age, 0)
                    self.non_open += int(any(abs(v - a) > 1e-6 for v, a in zip(values, self.opened)))
                    return
        self.rejected += 1

    def input_status(self, mono_ns):
        """Per-reader lifetime totals. A running timer alone says nothing about trigger input."""
        fresh = self.deadline is not None and mono_ns < self.deadline
        return dict(accepted=self.accepted, rejected=self.rejected, non_open=self.non_open,
                    fresh=fresh, closure=round(self.closure(self.values), 4) if fresh else 0.,
                    last_valid_age_ms=None if self.last_valid_ns is None
                    else round((mono_ns - self.last_valid_ns) / 1e6, 1))

    def sample(self, mono_ns):
        if self.deadline is not None and mono_ns >= self.deadline:
            self.clear()
        return self.values


def load_hands(profile):
    path = Path(profile) / 'arm_teleop.yaml'
    cfg = yaml.safe_load(path.read_text())['grippers']
    return tuple(SimHand(side, cfg[side]) for side in SIDES)


def _wrist_messages(side):
    """Pre-encode a moving, visibly marked one-second RGB-D test pattern."""
    import cv2
    import numpy as np
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from geometry_msgs.msg import TransformStamped

    cv2.setNumThreads(1)
    width, height = 640, 480
    frame = f"simulated_{side}_wrist_optical_frame"
    info = CameraInfo(width=width, height=height, distortion_model="plumb_bob")
    info.header.frame_id = frame
    info.d = [0.] * 5
    info.k = [520., 0., 319.5, 0., 520., 239.5, 0., 0., 1.]
    info.r = [1., 0., 0., 0., 1., 0., 0., 0., 1.]
    info.p = [520., 0., 319.5, 0., 0., 520., 239.5, 0., 0., 0., 1., 0.]
    tf = TransformStamped(child_frame_id=frame)
    tf.header.frame_id = "simulated_base_link"
    tf.transform.rotation.w = 1.
    tf.transform.translation.y = .24 if side == "left" else -.24
    frames = []
    for i in range(30):
        color = np.full((height, width, 3), 32, np.uint8)
        depth = np.full((height, width), 1000, np.uint16)
        x = 30 + 20 * (i if side == "left" else 29 - i)
        cv2.putText(color, f"SIMULATED {side.upper()} WRIST {i:02}", (18, 56),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 210, 255), 2)
        cv2.circle(color, (x, 240), 28, (220, 160, 40), -1)
        cv2.circle(depth, (x, 240), 28, 450, -1)
        messages = {"camera_info": info, "extrinsics": tf}
        for key, image, codec, fmt in (("color", color, ".jpg", "jpeg"), ("depth", depth, ".png", "png")):
            ok, data = cv2.imencode(codec, image)
            if not ok:
                raise RuntimeError(f"simulated {side} wrist: {key} encoding failed")
            msg = CompressedImage(format=fmt, data=data.tobytes())
            msg.header.frame_id = frame
            messages[key + "/compressed"] = msg
        frames.append(messages)
    return frames


class LocalSensors:
    """Feed CDR directly to the dedicated reader on its own executor thread."""

    def __init__(self, node, config, items):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from .sensor_sources import PREFIX, HAND, GROUPS

        self.sinks = {}
        topics = {i["topic"]: i["type"] for i in items}
        allowed = {PREFIX + t: kind for spec in GROUPS.values() for t, kind in spec.items()}
        if not topics or any(allowed.get(t) != kind for t, kind in topics.items()):
            raise ValueError("Unexpected simulated recording input")
        self.hand_topic = PREFIX + HAND
        self.hands = ()
        if self.hand_topic in topics:
            self.hands = load_hands(config["_simulated_hand_profile"])
            self.joints = JointState(name=[n for hand in self.hands for n in hand.names])
            self.joints.header.frame_id = FRAME_ID
            for side, hand in zip(SIDES, self.hands):
                def receive(msg, target=hand):
                    target.receive(msg, time.time_ns(), time.monotonic_ns())
                node.create_subscription(JointState, f"/action/{side}_hand/joint_states",
                                         receive, qos_profile_sensor_data)
            node.create_timer(.01, self._emit_hands)
        self.cameras = {}
        for side in SIDES:
            root = f"{PREFIX}/observation/cameras/{side}_wrist/"
            if any(t.startswith(root) for t in topics):
                self.cameras[root] = _wrist_messages(side)
        if self.cameras:
            node.create_timer(1 / 30, self._emit_cameras)

    def hand_inputs(self):
        now = time.monotonic_ns()
        return {side: hand.input_status(now) for side, hand in zip(SIDES, self.hands)}

    def _send(self, topic, message, now):
        from rclpy.serialization import serialize_message
        if topic in self.sinks:
            message.header.stamp.sec, message.header.stamp.nanosec = divmod(now, 1_000_000_000)
            self.sinks[topic](serialize_message(message))

    def _emit_hands(self):
        mono = time.monotonic_ns()
        self.joints.position = [v for hand in self.hands for v in hand.sample(mono)]
        self._send(self.hand_topic, self.joints, time.time_ns())

    def _emit_cameras(self):
        now = time.time_ns()
        for root, frames in self.cameras.items():
            for suffix, msg in frames[(now * 30 // 1_000_000_000) % len(frames)].items():
                self._send(root + suffix, msg, now)
