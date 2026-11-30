"""Start the two USB Gemini 305s and discover the Ethernet 335Le for x1 RGB."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def start_cameras(context):
    cameras = (
        ("wrist_left", "d405_left", LaunchConfiguration("left_serial").perform(context)),
        ("wrist_right", "d405_right", LaunchConfiguration("right_serial").perform(context)),
        ("head", "head", LaunchConfiguration("head_serial").perform(context)),
    )
    serials = [serial for _, _, serial in cameras]
    if not all(serials) or len(set(serials)) != len(serials):
        raise ValueError("Each camera requires a distinct, non-empty serial number.")

    actions = []
    for name, role, serial in cameras:
        topic = f"/observation/cameras/{role}/color/compressed"
        is_head = name == "head"
        actions.append(LogInfo(msg=f"{name}  SN={serial}  topic={topic}"))
        actions.append(Node(
            package="orbbec_camera",
            executable="orbbec_camera_node",
            namespace=name,
            name=name,
            output="screen",
            parameters=[{
                "camera_name": name,
                "serial_number": serial,
                "enumerate_net_device": is_head,
                "device_num": 3,
                "enable_color": True,
                "color_format": "MJPG",
                "color_width": 640,
                "color_height": 400 if is_head else 480,
                "color_fps": 30,
                "enable_depth": False,
                "enable_left_ir": False,
                "enable_right_ir": False,
                "enable_frame_sync": False,
                "enable_point_cloud": False,
                "enable_fps_boost": False,
            }],
            remappings=[("color/image_raw/compressed", topic)],
        ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("left_serial", default_value="CV2C861000NZ"),
        DeclareLaunchArgument("right_serial", default_value="CV2F861000RA"),
        DeclareLaunchArgument("head_serial", default_value="CPEW5630013L"),
        OpaqueFunction(function=start_cameras),
    ])
