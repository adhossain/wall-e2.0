"""
The whole robot:  ros2 launch walle_bringup robot.launch.py

Arguments
    camera:=true|false        the vision node (camera modes + the video stream)
    start_camera:=true|false  also start camera_ros here. Default false: on this
                              robot wall-e-camera.service already publishes
                              /camera/image_raw and owns the camera, and two
                              libcamera clients cannot share it
    lidar_driver:=builtin|rplidar|none
                              builtin = the C1 driver from the old firmware
                              rplidar = rplidar_ros (apt: ros-jazzy-rplidar-ros);
                                        re-measure the laser yaw if you switch
    web:=true|false           the web console on :5000
    params:=<file>            parameter file (default: config/walle.yaml)

Every node is its own process, so a crash in the OLED code cannot take the
drive down with it. The base node is the one that matters: if it dies the
car stops moving, and respawn brings it back.
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("walle_bringup"))
    params = LaunchConfiguration("params")
    urdf = (share / "urdf" / "walle.urdf").read_text()

    def hw(package, executable, name=None, respawn=True, condition=None, **kwargs):
        return Node(package=package, executable=executable, name=name or executable,
                    parameters=[params], respawn=respawn, respawn_delay=2.0,
                    output="screen", emulate_tty=True, condition=condition, **kwargs)

    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=str(share / "config" / "walle.yaml")),
        DeclareLaunchArgument("camera", default_value="true"),
        DeclareLaunchArgument("start_camera", default_value="false"),
        DeclareLaunchArgument("lidar_driver", default_value="builtin"),
        DeclareLaunchArgument("web", default_value="true"),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": urdf}], output="screen"),

        hw("walle_hardware", "base"),
        hw("walle_hardware", "imu"),
        hw("walle_hardware", "power"),
        # The ESP32 sensor board: bumper + head ToFs, encoders, cliff/battery ADC,
        # OLED. The HC-SR04 sonar node is retired (sonars removed 2026-11-07).
        hw("walle_hardware", "esp32"),
        hw("walle_hardware", "gimbal"),
        hw("walle_hardware", "leds"),
        hw("walle_hardware", "buzzer"),
        hw("walle_hardware", "ir_remote"),
        hw("walle_hardware", "oled"),

        hw("walle_hardware", "lidar",
           condition=IfCondition(EqualsSubstitution(LaunchConfiguration("lidar_driver"), "builtin"))),
        Node(package="rplidar_ros", executable="rplidar_node", name="lidar_rplidar",
             parameters=[{"serial_baudrate": 460800, "frame_id": "laser",
                          "angle_compensate": True, "scan_mode": "Standard"}],
             condition=IfCondition(EqualsSubstitution(LaunchConfiguration("lidar_driver"), "rplidar")), output="screen"),
        hw("walle_behaviors", "scan_filter"),

        hw("walle_behaviors", "behaviours"),
        # Node name "camera" -> it publishes /camera/image_raw.
        Node(package="camera_ros", executable="camera_node", name="camera",
             parameters=[params], respawn=True, respawn_delay=5.0,
             condition=IfCondition(LaunchConfiguration("start_camera")), output="screen"),
        hw("walle_behaviors", "vision", condition=IfCondition(LaunchConfiguration("camera"))),
        hw("walle_behaviors", "husky_track"),          # HuskyLens target -> gimbal

        hw("walle_web", "web", condition=IfCondition(LaunchConfiguration("web"))),
    ])
