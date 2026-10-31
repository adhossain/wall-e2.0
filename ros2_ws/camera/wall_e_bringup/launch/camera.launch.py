import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('wall_e_bringup'), 'config', 'camera.yaml')

    return LaunchDescription([
        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera',
            parameters=[params],
            respawn=True,
            respawn_delay=2.0,
            output='screen',
        ),
    ])
