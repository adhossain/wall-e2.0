"""
The camera on its own: camera_ros publishing /camera/image_raw (and
/camera/image_raw/compressed) from the Pi CSI camera.

Run by wall-e-camera.service, separately from robot.launch.py, so the camera
keeps streaming while the robot stack restarts. camera_ros is the source-built
submodule in ros2_ws/src/camera_ros (built against the Raspberry Pi libcamera
fork in /usr/local; do not install ros-jazzy-camera-ros).

Settings: config/camera.yaml (orientation, size, JPEG quality).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory("walle_bringup"), "config", "camera.yaml")
    return LaunchDescription([
        Node(
            package="camera_ros",
            executable="camera_node",
            name="camera",
            parameters=[params],
            respawn=True,
            respawn_delay=2.0,
            output="screen",
        ),
    ])
