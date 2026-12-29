"""Read-only dataset projections; never feed these topics back into control."""
from __future__ import annotations

import json
import math
import time


def _has_subscribers(pub) -> bool:
    """Return True unless a real ROS publisher reports zero active subscribers."""
    count = getattr(pub, 'get_subscription_count', None)
    return not callable(count) or count() > 0


class DatasetTopics:
    def __init__(self, node, config):
        from geometry_msgs.msg import PoseArray, PoseStamped, TwistStamped
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Float64MultiArray, String
        from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
        dataset_sub_qos = QoSProfile(
            depth=16,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        joint_sub_qos = QoSProfile(
            depth=128,
            history=HistoryPolicy.KEEP_LAST,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )

        self.node = node
        self._JointState = JointState
        self._PoseStamped = PoseStamped
        self._TwistStamped = TwistStamped
        self.publishers = {}
        self.subscriptions = []
        self.callbacks_handled = 0
        self.groups = config['joint_groups']

        try:
            from rclpy.node import Node as _RclpyNode
            use_raw = isinstance(node, _RclpyNode)
        except ImportError:
            use_raw = False
        self._use_raw = use_raw
        self._sub_count_cache: dict[int, tuple[float, bool]] = {}
        self._reusable_obs_poses = (
            {'left': PoseStamped(), 'right': PoseStamped()} if use_raw else None
        )
        self._reusable_obs_twists = (
            {'left': TwistStamped(), 'right': TwistStamped()} if use_raw else None
        )
        self._reusable_act_poses = (
            {'left': PoseStamped(), 'right': PoseStamped()} if use_raw else None
        )
        if use_raw:
            from rclpy.serialization import deserialize_message

        def subscribe(cls, topic, callback, target_pubs=(), *, qos=None):
            sub_qos = dataset_sub_qos if qos is None else qos
            if use_raw and target_pubs:
                targets = tuple(target_pubs)
                sub_holder: list = [None]

                def _process_one(msg_or_raw):
                    self.callbacks_handled += 1
                    if not any(self._pub_has_subscribers(pub) for pub in targets):
                        return
                    if isinstance(msg_or_raw, (bytes, bytearray, memoryview)):
                        msg_or_raw = deserialize_message(msg_or_raw, cls)
                    callback(msg_or_raw)

                def filtered(msg_or_raw, _cls=cls, _holder=sub_holder):
                    _process_one(msg_or_raw)
                    sub_obj = _holder[0]
                    sub_handle = getattr(sub_obj, 'handle', None)
                    if sub_handle is None or not callable(getattr(sub_handle, 'take_message', None)):
                        return
                    for _ in range(31):
                        try:
                            with sub_handle:
                                extra = sub_handle.take_message(_cls, True)
                        except Exception:
                            break
                        if not extra:
                            break
                        _process_one(extra[0])

                sub = node.create_subscription(cls, topic, filtered, sub_qos, raw=True)
                sub_holder[0] = sub
                self.subscriptions.append(sub)
                return
            def counted(msg, _cb=callback):
                self.callbacks_handled += 1
                _cb(msg)
            self.subscriptions.append(node.create_subscription(
                cls, topic, counted, sub_qos))

        from ..media.camera_metadata import CameraMetadata, EXTRINSICS_TOPIC

        self.camera_metadata = CameraMetadata(
            node, config.get('camera_metadata', {}), subscribe_joints=False
        )
        self.publishers.update(self.camera_metadata.publishers)
        self.subscriptions.extend(self.camera_metadata.subscriptions)

        for category, source in [('observation', '/observation/joint_states'),
                                 ('action', '/action/joint_states')]:
            pubs = [self.publisher(f'/{category}/{group}/joint_states', JointState)
                    for group in self.groups]
            if category == 'observation':
                obs_pose_pubs = [
                    self.publisher('/observation/left_arm/pose', PoseStamped),
                    self.publisher('/observation/right_arm/pose', PoseStamped),
                    self.publisher('/observation/left_arm/twist', TwistStamped),
                    self.publisher('/observation/right_arm/twist', TwistStamped),
                ]
                if getattr(self.camera_metadata, 'kinematics', None) is not None:
                    obs_pose_pubs.append(self.camera_metadata.publishers[EXTRINSICS_TOPIC])
                subscribe(JointState, source, self._on_observation_joints, pubs + obs_pose_pubs, qos=joint_sub_qos)
            else:
                act_pose_pubs = [
                    self.publisher('/action/left_arm/pose', PoseStamped),
                    self.publisher('/action/right_arm/pose', PoseStamped),
                ]
                subscribe(JointState, source, self._on_action_joints, pubs + act_pose_pubs, qos=joint_sub_qos)

        self._prev_obs_positions: dict[str, float] = {}
        self._prev_obs_stamp_ns: int | None = None
        self._latest_obs_positions: dict[str, float] = {}
        self.arm_kinematics = None
        kin_cfg = config.get('arm_kinematics') or {}
        if kin_cfg.get('urdf_path') and kin_cfg.get('arm_ee_links'):
            from .arm_kinematics import UrdfArmKinematics
            self.arm_kinematics = UrdfArmKinematics(
                kin_cfg['urdf_path'],
                kin_cfg.get('base_link', 'base_link'),
                kin_cfg['arm_ee_links'],
            )
        for category, source in [('observation', '/observation/ee_poses'),
                                 ('action', '/action/ee_poses')]:
            pubs = [self.publisher(f'/{category}/{side}_arm/ee_pose', PoseStamped)
                    for side in ('right', 'left')]
            subscribe(PoseArray, source, lambda msg, c=category: self.poses(c, msg), pubs)
        subscribe(PoseArray, '/internal/recording/action/ee_poses',
                  lambda msg: self.poses('action', msg),
                  (self.publishers['/action/right_arm/ee_pose'],
                   self.publishers['/action/left_arm/ee_pose']))
        if config.get('x1_recording_fk'):
            category = 'internal/recording/observation'
            pubs = [self.publisher(f'/{category}/{side}_arm/ee_pose', PoseStamped)
                    for side in ('right', 'left')]
            subscribe(PoseArray, f'/{category}/ee_poses',
                      lambda msg: self.poses(category, msg), pubs)
        base_pub = self.publisher('/action/base/velocity', TwistStamped)
        subscribe(Float64MultiArray, '/action/base/command', self.base, (base_pub,))
        headset_pub = self.publisher('/observation/headset/pose', PoseStamped)
        subscribe(String, '/vrdata', self.head, (headset_pub,))
        head_pubs = (
            self.publisher('/observation/head/pose', PoseStamped),
            self.publisher('/action/head/pose', PoseStamped),
        )
        subscribe(PoseArray, '/status/head/tracking_poses', self.robot_head, head_pubs)


    def _pub_has_subscribers(self, pub) -> bool:
        if not self._use_raw:
            return _has_subscribers(pub)
        now = time.monotonic()
        key = id(pub)
        cached = self._sub_count_cache.get(key)
        if cached is not None and (now - cached[0]) < 0.2:
            return cached[1]
        active = _has_subscribers(pub)
        self._sub_count_cache[key] = (now, active)
        return active

    def publisher(self, topic, cls):
        pub = self.node.create_publisher(cls, topic, 64)
        self.publishers[topic] = pub
        return pub

    def relay(self, topic, msg):
        """Republish immutable metadata under the standard observation namespace."""
        pub = self.publishers[topic]
        if _has_subscribers(pub):
            pub.publish(msg)

    def joints(self, category, msg):
        from sensor_msgs.msg import JointState
        indices = None
        name_count = len(msg.name)
        for group, names in self.groups.items():
            pub = self.publishers[f'/{category}/{group}/joint_states']
            if not self._pub_has_subscribers(pub):
                continue
            if indices is None:
                indices = {name: i for i, name in enumerate(msg.name)}
            # Do not fabricate absent joints or mix stale samples into a group.
            if not all(name in indices for name in names):
                continue
            names_list = list(names)
            kwargs = {'header': msg.header, 'name': names_list}
            for field in ('position', 'velocity', 'effort'):
                values = getattr(msg, field)
                if len(values) == name_count:
                    kwargs[field] = [values[indices[name]] for name in names_list]
            pub.publish(JointState(**kwargs))

    def _on_observation_joints(self, msg):
        meta = getattr(self, 'camera_metadata', None)
        if meta is not None and getattr(meta, 'kinematics', None) is not None:
            meta.joint_state(msg)
        self.joints('observation', msg)
        if self.arm_kinematics is None or len(msg.name) != len(msg.position):
            return
        left_pose_pub = self.publishers['/observation/left_arm/pose']
        right_pose_pub = self.publishers['/observation/right_arm/pose']
        left_twist_pub = self.publishers['/observation/left_arm/twist']
        right_twist_pub = self.publishers['/observation/right_arm/twist']
        want_l_pose = self._pub_has_subscribers(left_pose_pub)
        want_r_pose = self._pub_has_subscribers(right_pose_pub)
        want_l_twist = self._pub_has_subscribers(left_twist_pub)
        want_r_twist = self._pub_has_subscribers(right_twist_pub)
        need_obs_kin = want_l_pose or want_r_pose or want_l_twist or want_r_twist
        need_act_kin = (
            self._pub_has_subscribers(self.publishers['/action/left_arm/pose'])
            or self._pub_has_subscribers(self.publishers['/action/right_arm/pose'])
        )
        if not (need_obs_kin or need_act_kin):
            return
        pos_map = {
            name: float(val)
            for name, val in zip(msg.name, msg.position)
            if math.isfinite(float(val))
        }
        self._latest_obs_positions = pos_map
        if not need_obs_kin:
            return
        need_twist = want_l_twist or want_r_twist
        vel_map: dict[str, float] = {}
        if need_twist:
            stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
            if len(msg.velocity) == len(msg.name):
                vel_map = {
                    name: float(val)
                    for name, val in zip(msg.name, msg.velocity)
                    if math.isfinite(float(val))
                }
            dt = None
            if self._prev_obs_stamp_ns is not None and stamp_ns > 0 and self._prev_obs_stamp_ns > 0:
                cand = (stamp_ns - self._prev_obs_stamp_ns) * 1e-9
                if 0.001 <= cand <= 0.25:
                    dt = cand
            waist_names = {'leg_1', 'leg_2', 'zhi', 'JGJ_Joint', 'QGJ_Joint', 'YGJ_Joint', 'QG_Joint'}
            if dt is not None:
                for name, pos in pos_map.items():
                    if name in self._prev_obs_positions and (
                        name not in vel_map or (name in waist_names and vel_map.get(name, 0.0) == 0.0)
                    ):
                        vel_map[name] = (pos - self._prev_obs_positions[name]) / dt
            self._prev_obs_positions = pos_map
            if stamp_ns > 0:
                self._prev_obs_stamp_ns = stamp_ns
        PoseStamped = getattr(self, '_PoseStamped', None)
        TwistStamped = getattr(self, '_TwistStamped', None)
        if PoseStamped is None or TwistStamped is None:
            from geometry_msgs.msg import PoseStamped, TwistStamped
        for side, want_pose, want_twist, pose_pub, twist_pub in (
            ('left', want_l_pose, want_l_twist, left_pose_pub, left_twist_pub),
            ('right', want_r_pose, want_r_twist, right_pose_pub, right_twist_pub),
        ):
            if not (want_pose or want_twist):
                continue
            if want_twist:
                result = self.arm_kinematics.fk_and_twist(side, pos_map, vel_map)
                if result is None:
                    continue
                (px, py, pz), (qx, qy, qz, qw) = result[0]
                (vx, vy, vz), (wx, wy, wz) = result[1]
            else:
                fk_res = self.arm_kinematics.fk(side, pos_map)
                if fk_res is None:
                    continue
                (px, py, pz), (qx, qy, qz, qw) = fk_res
            if want_pose:
                out_pose = (
                    self._reusable_obs_poses[side]
                    if self._reusable_obs_poses is not None
                    else PoseStamped()
                )
                out_pose.header.stamp = msg.header.stamp
                out_pose.header.frame_id = self.arm_kinematics.base_link
                out_pose.pose.position.x, out_pose.pose.position.y, out_pose.pose.position.z = px, py, pz
                (
                    out_pose.pose.orientation.x,
                    out_pose.pose.orientation.y,
                    out_pose.pose.orientation.z,
                    out_pose.pose.orientation.w,
                ) = qx, qy, qz, qw
                pose_pub.publish(out_pose)
            if want_twist:
                out_twist = (
                    self._reusable_obs_twists[side]
                    if self._reusable_obs_twists is not None
                    else TwistStamped()
                )
                out_twist.header.stamp = msg.header.stamp
                out_twist.header.frame_id = self.arm_kinematics.base_link
                out_twist.twist.linear.x, out_twist.twist.linear.y, out_twist.twist.linear.z = vx, vy, vz
                out_twist.twist.angular.x, out_twist.twist.angular.y, out_twist.twist.angular.z = wx, wy, wz
                twist_pub.publish(out_twist)

    def _on_action_joints(self, msg):
        self.joints('action', msg)
        if self.arm_kinematics is None or len(msg.name) != len(msg.position):
            return
        left_pose_pub = self.publishers['/action/left_arm/pose']
        right_pose_pub = self.publishers['/action/right_arm/pose']
        want_l = self._pub_has_subscribers(left_pose_pub)
        want_r = self._pub_has_subscribers(right_pose_pub)
        if not (want_l or want_r):
            return
        PoseStamped = getattr(self, '_PoseStamped', None)
        if PoseStamped is None:
            from geometry_msgs.msg import PoseStamped
        pos_map = dict(self._latest_obs_positions)
        for name, val in zip(msg.name, msg.position):
            fval = float(val)
            if math.isfinite(fval):
                pos_map[name] = fval
        for want, side, pose_pub in (
            (want_l, 'left', left_pose_pub),
            (want_r, 'right', right_pose_pub),
        ):
            if not want:
                continue
            fk_res = self.arm_kinematics.fk(side, pos_map)
            if fk_res is None:
                continue
            (px, py, pz), (qx, qy, qz, qw) = fk_res
            out_pose = (
                self._reusable_act_poses[side]
                if self._reusable_act_poses is not None
                else PoseStamped()
            )
            out_pose.header.stamp = msg.header.stamp
            out_pose.header.frame_id = self.arm_kinematics.base_link
            out_pose.pose.position.x, out_pose.pose.position.y, out_pose.pose.position.z = px, py, pz
            (
                out_pose.pose.orientation.x,
                out_pose.pose.orientation.y,
                out_pose.pose.orientation.z,
                out_pose.pose.orientation.w,
            ) = qx, qy, qz, qw
            pose_pub.publish(out_pose)

    def poses(self, category, msg):
        from geometry_msgs.msg import PoseStamped
        if len(msg.poses) < 2:
            return
        for index, side in enumerate(('right', 'left')):
            pub = self.publishers[f'/{category}/{side}_arm/ee_pose']
            if _has_subscribers(pub):
                pub.publish(PoseStamped(header=msg.header, pose=msg.poses[index]))

    def base(self, msg):
        from geometry_msgs.msg import TwistStamped
        pub = self.publishers['/action/base/velocity']
        if not _has_subscribers(pub):
            return
        if len(msg.data) != 3 or not all(math.isfinite(v) for v in msg.data):
            return
        out = TwistStamped()
        # Source Float64MultiArray has no header; this is bridge receipt time.
        out.header.stamp = self.node.get_clock().now().to_msg()
        out.header.frame_id = 'base_command'
        out.twist.angular.z, out.twist.linear.x, out.twist.linear.y = msg.data
        pub.publish(out)

    def robot_head(self, msg):
        """Split [actual, target] camera-head poses in the robot base frame."""
        from geometry_msgs.msg import PoseStamped
        if len(msg.poses) < 2:
            return
        for topic, pose in (
            ('/observation/head/pose', msg.poses[0]),
            ('/action/head/pose', msg.poses[1]),
        ):
            pub = self.publishers[topic]
            if _has_subscribers(pub):
                pub.publish(PoseStamped(header=msg.header, pose=pose))

    def head(self, msg):
        from geometry_msgs.msg import PoseStamped
        pub = self.publishers['/observation/headset/pose']
        if not _has_subscribers(pub):
            return
        try:
            data = json.loads(msg.data)
            if not data['tracking']['head']:
                return
            pose = data['poses']['head']
            p, q = pose['position'], pose['quaternion']
            if len(p) != 3 or len(q) != 4 or not all(math.isfinite(v) for v in [*p, *q]):
                return
            if sum(v*v for v in q) < 1e-12:
                return
            out = PoseStamped()
            # Preserve original VR coordinates. vr_timestamp remains in /vrdata.
            out.header.stamp = self.node.get_clock().now().to_msg()
            out.header.frame_id = 'vr_tracking'
            out.pose.position.x, out.pose.position.y, out.pose.position.z = p
            (out.pose.orientation.x, out.pose.orientation.y,
             out.pose.orientation.z, out.pose.orientation.w) = q
            pub.publish(out)
        except (ValueError, TypeError, KeyError):
            return


def load_arm_kinematics_config(config, config_dir):
    from .arm_kinematics import load_arm_kinematics_config as _load
    return _load(config, config_dir)


def load_joint_groups(config, config_dir):
    """Resolve split groups from the active robot profile, including profiles without waist."""
    from adapters.core.runtime_config import unified_profile
    from ..robot.robot_api import RobotApiProfile, selected_profile
    import yaml
    directory = selected_profile(config, config_dir)
    if unified_profile(directory):
        api = RobotApiProfile(directory)
        return {group: [api.joints[n]['public_name'] for n in names]
                for group, names in api.groups.items() if group != 'whole_body'}
    adapter = yaml.safe_load((directory / 'arm_teleop.yaml').read_text())
    groups = {f'{side}_arm': list(arm['joint_names']) for side, arm in adapter['arms'].items()}
    waist = adapter.get('body', {}).get('waist_joint_names', [])
    if waist:
        groups['waist'] = list(waist)
    return groups
