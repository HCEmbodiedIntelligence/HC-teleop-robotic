"""Typed command endpoints advertised by the active Robot API profile."""

SERVO_TYPES = {
    'servo_j': 'sensor_msgs/msg/JointState',
    'servo_p': 'geometry_msgs/msg/PoseStamped',
}
RECORDING_KEY = 'hc_public_servo_recording'
RECORDING_VERSION = 'v1'


def public_servo_topics(info):
    topics = {}
    for group, spec in info.get('groups', {}).items():
        for mode, message_type in SERVO_TYPES.items():
            endpoint = spec.get('endpoints', {}).get(mode)
            if mode in spec.get('commands', ()) and endpoint == f'/control/motion/{group}/{mode}':
                topics[endpoint] = message_type
    return topics
