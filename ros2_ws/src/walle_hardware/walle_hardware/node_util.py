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
import os
import time
from types import SimpleNamespace

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
SENSOR = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)

OK, WARN, ERROR = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR


def make_executor():
    """rclpy's EventsExecutor by default: it queues ready entities from the
    middleware in C++ instead of re-building a Python wait set on every wake-up,
    which is most of what a callback costs on the Pi -- same callbacks, same
    rates, less CPU. Still marked experimental in Jazzy, so
    WALLE_EXECUTOR=single (in walle.service's environment) brings back the
    standard SingleThreadedExecutor."""
    if os.environ.get("WALLE_EXECUTOR", "events") == "events":
        try:
            from rclpy.experimental import EventsExecutor
            return EventsExecutor()
        except Exception:              # noqa: BLE001 -- older rclpy: the standard one
            pass
    return SingleThreadedExecutor()


def run(node_factory, args=None) -> None:
    """Spin one node until Ctrl-C or launch shuts it down, then call its
    shutdown() -- which talks to hardware only, so it still works after the
    ROS context has gone."""
    rclpy.init(args=args)
    node = node_factory()
    executor = make_executor()
    executor.add_node(node)
    try:
        executor.spin()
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


# -- power mode ---------------------------------------------------------------
# The web bridge decides when the robot is idle and publishes "sleep" or
# "awake" here (latched). Nodes pause their sensors while asleep; anything
# that receives a command while asleep asks for a wake on POWER_REQUEST.
POWER_TOPIC = "/walle/power_mode"
POWER_REQUEST = "/walle/power_request"


def watch_power_mode(node: Node, on_change) -> None:
    """Call on_change(sleeping: bool) whenever the power mode changes."""
    state = {"sleeping": False}

    def callback(msg: String) -> None:
        sleeping = msg.data.strip() == "sleep"
        if sleeping != state["sleeping"]:
            state["sleeping"] = sleeping
            on_change(sleeping)

    node.create_subscription(String, POWER_TOPIC, callback, LATCHED)


def slow_when_asleep(node: Node, timer, asleep_period_s: float) -> None:
    """Stretch a timer to asleep_period_s while the robot sleeps; back to its
    own period the moment it wakes. Every rclpy wake-up rebuilds the wait set,
    which at the 600 MHz sleep clock costs several ms -- a 10 Hz timer with
    nothing to do was ~5% of a core. Awake, nothing changes."""
    registry = getattr(node, "_walle_slow_timers", None)
    if registry is None:
        registry = node._walle_slow_timers = []

        def on_change(sleeping: bool) -> None:
            for t, awake_ns, asleep_ns in registry:
                t.timer_period_ns = asleep_ns if sleeping else awake_ns
                if not t.is_canceled():
                    t.reset()           # the new period counts from now
        watch_power_mode(node, on_change)
    registry.append((timer, timer.timer_period_ns, int(asleep_period_s * 1e9)))


# -- fixed transforms ------------------------------------------------------------
# The guards only need the lidar's yaw on the robot, which never changes. A
# tf2 TransformListener would also take every /tf message (odometry, ~20 Hz)
# into Python just to throw it away, and in rclpy that costs real CPU. So
# read the latched /tf_static once instead.
STATIC_TF = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def watch_static_yaw(node: Node, parent: str, on_yaw) -> None:
    """Call on_yaw(child_frame, yaw_rad) for each fixed transform from parent."""
    from tf2_msgs.msg import TFMessage

    def callback(msg) -> None:
        for transform in msg.transforms:
            if transform.header.frame_id == parent:
                on_yaw(transform.child_frame_id, yaw_of(transform.transform.rotation))

    node.create_subscription(TFMessage, "/tf_static", callback, STATIC_TF)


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
        self._last_diag = 0.0
        self._last_level = None
        self._last_status = 0.0
        self._status_level = None
        # Asleep, nobody is watching closely: send at most every SLEEP_STATUS_S
        # (sooner if the level changes). Seventeen nodes at 2-5 Hz cost the web
        # bridge most of a core at the 600 MHz sleep clock. Awake: unchanged.
        self.sleeping = False
        watch_power_mode(node, self._on_power)

    SLEEP_STATUS_S = 2.0          # well inside the bridge's 5 s staleness limit
    SLEEP_DIAG_S = 10.0

    def _on_power(self, sleeping: bool) -> None:
        self.sleeping = sleeping

    def publish(self, status: dict, level: int = OK, message: str = "") -> None:
        now = time.monotonic()
        if (self.sleeping and level == self._status_level
                and now - self._last_status < self.SLEEP_STATUS_S):
            return
        self._last_status, self._status_level = now, level
        self._status.publish(String(data=dumps(status)))
        # Diagnostics at most once a second (or at once when the level
        # changes): fourteen nodes at their status rates made ~55 msg/s.
        if level == self._last_level and now - self._last_diag < (
                self.SLEEP_DIAG_S if self.sleeping else 1.0):
            return
        self._last_diag, self._last_level = now, level
        diag = DiagnosticStatus(level=level, name=f"walle/{self.name}",
                                message=message or ("ok" if level == OK else "fault"),
                                hardware_id=self.hardware_id)
        diag.values = [KeyValue(key=str(k), value=str(v)) for k, v in status.items()
                       if not isinstance(v, (dict, list))]
        array = DiagnosticArray()
        array.header.stamp = self.node.get_clock().now().to_msg()
        array.status = [diag]
        self._diag.publish(array)
