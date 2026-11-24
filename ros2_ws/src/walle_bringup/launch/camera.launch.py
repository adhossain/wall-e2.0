"""
The camera on its own: camera_ros publishing /camera/image_raw (and
/camera/image_raw/compressed) from the Pi CSI camera.

Run by wall-e-camera.service, separately from robot.launch.py, so the camera
keeps streaming while the robot stack restarts. camera_ros is the source-built
submodule in ros2_ws/src/camera_ros (built against the Raspberry Pi libcamera
fork in /usr/local; do not install ros-jazzy-camera-ros).

Settings: config/camera.yaml (orientation, size, JPEG quality).

No camera, no node: the Pi only looks for a CSI camera at boot
(camera_auto_detect), and if it found none there is no "unicam" video device.
camera_node then aborts with "no cameras available" -- and with respawn on it
did so every 4 s, ~2000 times one night (2026-11-22). Each crash left stale
Fast DDS shared-memory ports behind, discovery degraded across the whole
robot and the web console froze. So the node is started only when the boot
found a camera, and a camera that keeps failing is given up on after
RESPAWN_MAX_RETRIES. Plug the ribbon in and reboot to get it back.
"""
import glob
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node

RESPAWN_MAX_RETRIES = 10


def camera_detected() -> bool:
    for path in glob.glob("/sys/class/video4linux/video*/name"):
        try:
            with open(path, encoding="utf-8") as handle:
                if handle.read().startswith("unicam"):
                    return True
        except OSError:
            continue
    return False


def generate_launch_description():
    if not camera_detected():
        return LaunchDescription([LogInfo(msg=(
            "no CSI camera detected at boot -- camera node not started "
            "(connect the ribbon and reboot)"))])
    params = os.path.join(get_package_share_directory("walle_bringup"), "config", "camera.yaml")
    return LaunchDescription([
        Node(
            package="camera_ros",
            executable="camera_node",
            name="camera",
            parameters=[params],
            respawn=True,
            respawn_delay=5.0,
            respawn_max_retries=RESPAWN_MAX_RETRIES,
            output="screen",
        ),
    ])
