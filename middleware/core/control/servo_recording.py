"""Recording-only ROS mirrors for selected public ServoJ commands."""
from dataclasses import dataclass


@dataclass
class ServoJRequest:
    """Carry a public request with its native command through the latest-target queue."""
    send: object
    message: object
    group: str

    def __call__(self, native):
        self.send(native)


class ServoJRecording:
    def __init__(self, node, endpoints):
        from sensor_msgs.msg import JointState

        self.publishers = {group: node.create_publisher(JointState, '/internal/recording' + endpoint, 10)
                           for group, endpoint in endpoints.items()}

    def publish(self, group, message):
        self.publishers[group].publish(message)
