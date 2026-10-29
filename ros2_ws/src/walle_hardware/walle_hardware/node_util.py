"""
Small helpers every Wall-E node uses.

Status: each node publishes a JSON dict on ~/status (std_msgs/String,
latched) for the web console, which merges them into the telemetry the old
UI already understands. The same call publishes a DiagnosticStatus on
/diagnostics, so `ros2 topic echo /diagnostics` or rqt_robot_monitor shows
the robot's health without the web UI.

Typed sensor data (scans, odometry, ranges, battery, images) goes on
standard sensor_msgs/nav_msgs topics; the JSON is only the human-readable
detail that has no standard message.
"""

from __future__ import annotations

import json
import math
from types import SimpleNamespace

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR


def run(node_factory, args=None) -> None:
    """Spin one node until Ctrl-C or launch shuts it down, then call its
    shutdown() -- which talks to hardware only, so it still works after the
    ROS context has gone."""
    rclpy.init(args=args)
    node = node_factory()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # Hardware first, and immune to a second Ctrl-C (launch forwards
        # one, a terminal often sends another): braking matters, tidy
        # teardown does not.
        try:
            shutdown = getattr(node, "shutdown", None)
            if shutdown is not None:
                shutdown()
        except KeyboardInterrupt:
            pass
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except (KeyboardInterrupt, Exception):
            pass


def declare(node: Node, defaults: dict) -> SimpleNamespace:
    """Declare every parameter with its default and return the values.

    Dotted names become nested-free attribute names: "steering.center_us"
    is available as .steering_center_us.
    """
    values = {}
    for name, default in defaults.items():
        node.declare_parameter(name, default)
        values[name.replace(".", "_")] = node.get_parameter(name).value
    return SimpleNamespace(**values)


def _clean(value):
    """JSON cannot hold NaN or infinity; the browser gets null instead."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_clean(v) for v in value]
    return value


def dumps(data) -> str:
    return json.dumps(_clean(data), separators=(",", ":"))


class StatusPublisher:
    def __init__(self, node: Node, hardware_id: str = "") -> None:
        self.node = node
        self.name = node.get_name()
        self.hardware_id = hardware_id or self.name
        self._status = node.create_publisher(String, "~/status", LATCHED)
        self._diag = node.create_publisher(DiagnosticArray, "/diagnostics", 10)

    def publish(self, status: dict, level: int = OK, message: str = "") -> None:
        self._status.publish(String(data=dumps(status)))
        diag = DiagnosticStatus(level=level, name=f"walle/{self.name}",
                                message=message or ("ok" if level == OK else "fault"),
                                hardware_id=self.hardware_id)
        diag.values = [KeyValue(key=str(k), value=str(v)) for k, v in status.items()
                       if not isinstance(v, (dict, list))]
        array = DiagnosticArray()
        array.header.stamp = self.node.get_clock().now().to_msg()
        array.status = [diag]
        self._diag.publish(array)
