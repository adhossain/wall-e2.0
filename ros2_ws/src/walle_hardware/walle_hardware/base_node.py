"""
The base node: rear-wheel drive, servo steering, wheel encoders, odometry.

THE SINGLE CHOKE POINT. Every path that moves the car ends in drive() below
-- the web UI, the IR remote, the behaviours, camera line-following, and
anything on /cmd_vel such as nav2. The cliff and collision guards live here
and nowhere else, so no caller can forget them. Earlier versions of the old
firmware guarded further up and leaked: the command dispatcher, the
behaviours and the camera modes each had to remember, and one of them
always did not.

Guards are re-evaluated on every control tick and on every cliff reading,
not only when a command arrives, so a car already rolling toward an edge is
stopped by the same code that would refuse to start it.

Inputs
    /cmd_drive  walle_interfaces/DriveCommand  throttle % and steer fraction
    /cmd_vel    geometry_msgs/Twist            m/s and rad/s, for planners
    /cliff/state, /range/front, /range/rear, /scan_filtered, /imu/data
Outputs
    /odom (+ TF odom -> base_link), /joint_states (rear wheels), ~/status

Speeds are -100..100 percent, positive forward. Steering angles are
degrees, positive LEFT. The H-bridge is driven in slow-decay mode, so zero
throttle brakes rather than coasts.

Odometry: encoders for distance, the gyro for heading. Wheel-derived
heading was wrong on the tracked chassis and is only slightly better on
this one; the gyro measures the rotation itself. Without an IMU it falls
back to the Ackermann kinematics (v * tan(angle) / wheelbase) and says so.
"""

from __future__ import annotations

import math
import time
from collections import deque

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import Imu, JointState, LaserScan, Range
from std_msgs.msg import Int32MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from walle_interfaces.msg import CliffState, DriveCommand

from . import calibration, guards, scan_geometry
from . import steering as geo
from .drivers import i2c, pca9685
from .drivers.quadrature import Encoders
from .node_util import (ERROR, OK, POWER_REQUEST, SENSOR, WARN, StatusPublisher, declare,
                        dumps, run, slow_when_asleep, watch_power_mode, watch_static_yaw)

class _WheelCount:
    def __init__(self) -> None:
        self.skipped = 0


class EspEncoders:
    """Wheel counts from the ESP32 sensor board (/esp32/encoders, published
    by the esp32 node at 100 Hz). Same interface as the GPIO Encoders.
    Counts start from zero at the first message, so a board that has been
    counting for an hour does not look like a sudden journey."""

    available = True
    blocked: dict = {}

    def __init__(self, node: Node, left_invert: bool = False, right_invert: bool = False) -> None:
        self.left = _WheelCount()
        self.right = _WheelCount()
        self.signs = (-1 if left_invert else 1, -1 if right_invert else 1)
        self.base = None
        self.value = (0, 0)
        self.updated_at = 0.0
        node.create_subscription(Int32MultiArray, "/esp32/encoders", self._on_counts, SENSOR)

    def _on_counts(self, msg: Int32MultiArray) -> None:
        if len(msg.data) < 2:
            return
        raw = (msg.data[0] * self.signs[0], msg.data[1] * self.signs[1])
        if self.base is None:
            self.base = raw
        self.value = (raw[0] - self.base[0], raw[1] - self.base[1])
        if len(msg.data) >= 4:
            self.left.skipped, self.right.skipped = int(msg.data[2]), int(msg.data[3])
        self.updated_at = time.monotonic()

    def counts(self) -> tuple[int, int]:
        return self.value

    def close(self) -> None:
        pass


DEFAULTS = {
    "i2c_bus": 1,
    "pca9685_address": 0x5F,         # HAT V3. NOT the usual 0x40.
    "pwm_frequency": 50,             # shared with the servos, so 50 Hz
    # -- motors: PCA9685 channels 8..15 feed the on-board dual H-bridge
    "motor.channels": [15, 14, 12, 13, 11, 10, 8, 9],   # (IN1, IN2) for ports 1..4
    "motor.left_port": 1,
    "motor.right_port": 2,
    "motor.left_invert": False,
    "motor.right_invert": False,
    "motor.left_trim": 0.0,
    "motor.right_trim": 0.0,
    "motor.deadband": 18.0,
    "max_speed": 100.0,
    "speed_at_lock": 35.0,
    # -- steering
    "steering.channel": 3,
    "steering.center_us": 1610.0,
    "steering.left_lock_us": 2000.0,
    "steering.right_lock_us": 960.0,
    "steering.left_lock_deg": 23.1,
    "steering.right_lock_deg": 28.7,
    "steering.margin_deg": 2.0,
    "wheelbase_m": 0.16,
    "track_m": 0.12,
    # -- encoders and odometry
    "encoder.enabled": True,
    "encoder.source": "gpio",        # gpio = Pi pins below; esp32 = the sensor board
    "encoder.left_pins": [4, 7],
    "encoder.right_pins": [19, 13],
    "encoder.left_invert": False,
    "encoder.right_invert": False,
    "encoder.counts_per_m_left": 2766.0,
    "encoder.counts_per_m_right": 2756.0,
    "encoder.speed_window_s": 0.25,
    "wheel_radius_m": 0.0341,
    "odom.gyro_deadband_dps": 0.3,
    "odom.publish_tf": True,
    "odom.publish_hz": 20.0,
    "odom.frame_id": "odom",
    "base_frame_id": "base_link",
    "imu_stale_s": 0.2,
    # -- commands
    "cmd_timeout_s": 0.5,
    "top_speed_ms": 0.70,
    "control_hz": 50.0,
    "status_hz": 5.0,
    # -- cliff guard
    "cliff.guard": True,
    # Rear cliff (fw 8): refuses REVERSING on a confirmed drop behind. Fails open
    # (an uncalibrated, silent or off-scale rear sensor blocks nothing).
    "cliff.rear_guard": True,
    # The console's "disable all movement guards" switch: cliff, front/rear
    # ToF, lidar and stall all let commands through. Live only, never saved --
    # a restart always brings every guard back.
    "guards.off": False,
    "cliff.stale_s": 0.5,
    "cliff.clear_reverse_m": 0.05,
    "cliff.latch_fallback_s": 10.0,
    # -- collision guard (sonar + lidar)
    "collision.guard": True,
    "collision.min_cm": 5.0,
    "collision.top_speed_cms": 69.9,
    "collision.brake_cm": 9.0,
    "collision.sensor_latency_s": 0.12,
    "collision.block_on_fault": False,
    "collision.rear_sonar": True,
    "collision.range_stale_s": 1.0,
    # How far each sonar's face sits behind its end's outermost point. The
    # sonar measures from its own face; this keeps min_cm true at the bumper.
    "collision.front_sonar_setback_cm": 0.0,
    "collision.rear_sonar_setback_cm": 0.0,
    # Nudges (DriveCommand.max_travel_m): a few cm at low speed, measured by
    # the encoders; the guard then needs room for that, not a stopping distance.
    "collision.nudge_max_m": 0.05,
    "collision.nudge_max_speed": 30.0,
    "collision.nudge_margin_cm": 1.5,
    # Floor echo: on a ridged rubber mat both sonars hear the floor itself at
    # a steady ~13 cm (tile reflects it away). A real object gets closer as
    # the car moves toward it; a floor echo moves with the car. A reading
    # that holds still over echo_learn_m of travel toward it, while the lidar
    # sees that path clear, is ignored until it changes.
    "collision.echo_learn_m": 0.025,
    "collision.echo_hold_cm": 1.5,
    "collision.echo_band_cm": 2.5,
    "collision.echo_min_cm": 8.0,
    "collision.echo_max_cm": 30.0,
    "lidar_guard.enabled": True,
    # The body swept along its path (straight or the steering arc), in
    # base_link: the lidar's x and the body's half width. Ends come from the
    # overhangs below (lidar centre to front-most / rear-most point).
    "lidar_guard.lidar_x_m": 0.115,
    "lidar_guard.body_half_width_m": 0.08,
    "lidar_guard.side_margin_m": 0.03,
    "lidar_guard.lookahead_m": 0.5,
    "lidar_guard.front_overhang_m": 0.14,
    "lidar_guard.rear_overhang_m": 0.16,
    "lidar_guard.stale_s": 0.5,
    "lidar_guard.laser_frame": "laser",
    # -- stall detection
    "stall.min_speed": 10.0,
    "stall.grace_s": 0.5,
    "stall.window_s": 0.7,
    "stall.min_travel_m": 0.015,
    "stall.guard": False,
    # Traction boost: high-drag floors (rubber mat) slow the wheels at low
    # throttle until they read as stalled. While the sensors see open space,
    # add up to boost_max throttle points; only declare a stall once fully
    # boosted and still not moving. 0 = off.
    "stall.boost_max": 30.0,
    "stall.boost_rate": 60.0,          # points per second, up and down
    "stall.boost_below_ms": 0.05,      # boost while slower than this
    "stall.boost_clear_cm": 25.0,      # ...and nothing seen closer than this
    # -- heading hold (OFF: the steering cannot resolve the correction)
    "heading_hold.enabled": False,
    "heading_hold.kp": 0.5,
    "heading_hold.ki": 1.0,
    "heading_hold.max_deg": 8.0,
    "heading_hold.trim_deg": 0.0,
    "heading_hold.smoothing": 0.5,
    "heading_hold.deadband_dps": 0.3,
    "heading_hold.min_speed": 15.0,
}

STEERING_PARAMS = ("steering.center_us", "steering.left_lock_us", "steering.right_lock_us",
                   "steering.left_lock_deg", "steering.right_lock_deg", "steering.margin_deg")
_SAVED_STEERING = {"center_us": "steering.center_us", "left_lock_us": "steering.left_lock_us",
                   "right_lock_us": "steering.right_lock_us",
                   "left_lock_deg": "steering.left_lock_deg",
                   "right_lock_deg": "steering.right_lock_deg"}


def _apply_trim(speed: float, trim: float) -> float:
    """Apply trim to the magnitude, never to the signed value.

    Adding trim to the signed speed is right going forwards and wrong in
    reverse, and a negative trim could flip a wheel into reverse on small
    commands. math.copysign is the wrong tool too: copysign(-5, 50) is +5.
    """
    if not speed:
        return 0.0
    direction = 1.0 if speed > 0 else -1.0
    return max(0.0, min(100.0, abs(speed) + trim)) * direction


def _scale(speed: float, deadband: float) -> float:
    """Map 0..100 onto deadband..100 so small commands still move the wheels."""
    magnitude = min(100.0, abs(float(speed)))
    if magnitude < 1.0:
        return 0.0
    scaled = deadband + (100.0 - deadband) * (magnitude / 100.0)
    return scaled / 100.0 if speed >= 0 else -scaled / 100.0


class BaseNode(Node):
    def __init__(self) -> None:
        super().__init__("base")
        self.p = declare(self, DEFAULTS)
        self._yaml_steering = {name: float(getattr(self.p, name.replace(".", "_")))
                               for name in _SAVED_STEERING.values()}
        self._load_saved_steering()
        self.steer_cfg = self._steering_config()

        # -- hardware ------------------------------------------------------
        i2c.configure(self.p.i2c_bus)
        self.pwm = None
        self.pwm_error = ""
        try:
            self.pwm = pca9685.device(self.p.pca9685_address, self.p.pwm_frequency)
        except OSError as exc:
            self.pwm_error = f"PCA9685 at 0x{self.p.pca9685_address:02X}: {exc}"
            self.get_logger().error(f"{self.pwm_error} -- the car cannot move")

        self.encoders = None
        self.encoder_blocked = {"encoders": "disabled in config"}
        if self.p.encoder_enabled and str(self.p.encoder_source).lower() == "esp32":
            self.encoders = EspEncoders(self, self.p.encoder_left_invert,
                                        self.p.encoder_right_invert)
            self.encoder_blocked = {}
        elif self.p.encoder_enabled:
            self.encoders = Encoders(tuple(self.p.encoder_left_pins),
                                     tuple(self.p.encoder_right_pins),
                                     self.p.encoder_left_invert, self.p.encoder_right_invert)
            self.encoder_blocked = dict(self.encoders.blocked)
            if not self.encoders.available:
                self.get_logger().warning(f"encoders unavailable: {self.encoder_blocked}")
                self.encoders = None

        # -- command state -------------------------------------------------
        self.cmd_speed = 0.0
        self.cmd_angle = 0.0          # degrees, positive left
        self.cmd_steer_fraction = 0.0
        self.cmd_source = ""
        self.cmd_time = None          # monotonic; None = no live command
        self.timed_out = True
        self.preview_pulse = None     # steering calibration preview, us
        self.angle = 0.0              # what the servo was last told
        self.output = (0.0, 0.0)      # rear wheels after trim, -100..100
        self.refused = ""
        self._guard_error = ""

        # -- sensor caches: (message, monotonic receipt time) ---------------
        self.cliff = None
        self.cliff_rear = None
        self.ranges = {"front": None, "rear": None}
        self.scan = None
        self.imu = None
        self.laser_yaw = None

        # -- cliff latch (needs the encoders, so it lives here) -------------
        self.latched = False
        self.latch_mark = None
        self.latched_at = 0.0

        # -- odometry --------------------------------------------------------
        self.x = self.y = self.theta = 0.0
        self.travelled = 0.0
        self.heading_source = "none"
        self._last_counts = self.encoders.counts() if self.encoders else (0, 0)
        self._last_odom = time.monotonic()
        self._last_odom_pub = 0.0
        self._history: deque = deque(maxlen=64)       # (t, left_m, right_m)

        # -- stall detection -------------------------------------------------
        self.stalled = False
        self._stall_mark = None
        self._stall_since = 0.0
        self._driving_since = None
        self._stall_direction = 0
        self.boost = 0.0
        self._boost_allowed = False
        self.nudge_start: float | None = None     # encoder distance where it began
        self.floor_echo: dict[str, float | None] = {"front": None, "rear": None}
        self._echo_ref: dict[str, tuple[float, float] | None] = {"front": None, "rear": None}
        self.nudge_limit = 0.0
        self.nudge_sign = 0

        # -- heading hold ----------------------------------------------------
        self.hold_yaw = 0.0
        self.hold_integral = 0.0
        self.hold_correction = self.p.heading_hold_trim_deg

        # -- ROS plumbing ----------------------------------------------------
        self.add_on_set_parameters_callback(self._on_params)
        watch_static_yaw(self, self.p.base_frame_id, self._on_static_yaw)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.status = StatusPublisher(self, "rear motors, steering servo, encoders")

        self.create_subscription(DriveCommand, "/cmd_drive", self._on_drive, 10)
        self.create_subscription(Twist, "/cmd_vel", self._on_twist, 10)
        self.create_subscription(CliffState, "/cliff/state", self._on_cliff, SENSOR)
        self.create_subscription(CliffState, "/cliff/rear/state", self._on_cliff_rear, SENSOR)
        self.create_subscription(Range, "/range/front", lambda m: self._on_range("front", m), SENSOR)
        self.create_subscription(Range, "/range/rear", lambda m: self._on_range("rear", m), SENSOR)
        self.create_subscription(LaserScan, "/scan_filtered", self._on_scan, SENSOR)
        self.create_subscription(Imu, "/imu/data", self._on_imu, SENSOR)

        self.create_service(Trigger, "~/cliff_reset", self._srv_cliff_reset)
        self.create_service(Trigger, "~/odom_reset", self._srv_odom_reset)
        self.create_service(Trigger, "~/coast", self._srv_coast)
        self.create_service(Trigger, "~/steering_save", self._srv_steering_save)
        self.create_service(Trigger, "~/steering_revert", self._srv_steering_revert)
        self.sleeping = False
        self.wake_pub = self.create_publisher(String, POWER_REQUEST, 10)
        watch_power_mode(self, self._on_power)

        self.control_timer = self.create_timer(1.0 / self.p.control_hz, self._tick)
        slow_when_asleep(self, self.create_timer(1.0 / self.p.status_hz, self._publish_status), 2.0)

        self._write_steering(0.0)
        self._output(0.0, 0.0)
        self.get_logger().info(
            f"base ready: steering centre {self.steer_cfg.center_us:.0f} us, "
            f"encoders {'up' if self.encoders else 'DOWN'}, "
            f"PCA9685 {'up' if self.pwm else 'DOWN'}")

    # ======================================================================
    # Parameters and steering calibration
    # ======================================================================
    def _load_saved_steering(self) -> None:
        """Pulses saved from the web UI's sliders override the YAML."""
        saved = calibration.read().get("steering", {})
        updates = []
        for key, name in _SAVED_STEERING.items():
            try:
                value = float(saved[key])
            except (KeyError, TypeError, ValueError):
                continue
            if key.endswith("_us") and not 900 <= value <= 2100:
                continue
            updates.append(Parameter(name, Parameter.Type.DOUBLE, value))
        if updates:
            self.set_parameters_atomically(updates)
            for param in updates:
                setattr(self.p, param.name.replace(".", "_"), param.value)
            self.get_logger().info(f"steering calibration loaded from {calibration.calibration_file()}")

    def _steering_config(self) -> geo.SteeringConfig:
        p = self.p
        return geo.SteeringConfig(
            center_us=p.steering_center_us, left_lock_us=p.steering_left_lock_us,
            right_lock_us=p.steering_right_lock_us, left_lock_deg=p.steering_left_lock_deg,
            right_lock_deg=p.steering_right_lock_deg, margin_deg=p.steering_margin_deg,
            wheelbase_m=p.wheelbase_m, track_m=p.track_m)

    def _on_params(self, params) -> SetParametersResult:
        proposed = {name: getattr(self.p, name.replace(".", "_")) for name in STEERING_PARAMS}
        changed_pulse = None
        for param in params:
            if param.name in proposed:
                proposed[param.name] = float(param.value)
                if param.name.endswith("_us"):
                    changed_pulse = param.name
        error = geo.validate_pulses(proposed["steering.center_us"],
                                    proposed["steering.left_lock_us"],
                                    proposed["steering.right_lock_us"])
        if error:
            return SetParametersResult(successful=False, reason=error)
        for param in params:
            setattr(self.p, param.name.replace(".", "_"), param.value)
        self.steer_cfg = self._steering_config()
        if changed_pulse:
            # Live calibration from the UI: stop first (a lock preview mid-drive
            # would swerve the car), then point the wheels at the new pulse so
            # it can be judged. Held until the next drive command.
            self.cmd_speed = 0.0
            self.cmd_steer_fraction = 0.0
            self.preview_pulse = proposed[changed_pulse]
            self.angle = {"steering.center_us": 0.0,
                          "steering.left_lock_us": self.steer_cfg.left_lock_deg,
                          "steering.right_lock_us": -self.steer_cfg.right_lock_deg}[changed_pulse]
            self._output(0.0, 0.0)
            self._servo_pulse(self.preview_pulse)
        return SetParametersResult(successful=True)

    def _srv_steering_save(self, _req, res):
        cfg = self.steer_cfg
        values = {"center_us": int(round(cfg.center_us)),
                  "left_lock_us": int(round(cfg.left_lock_us)),
                  "right_lock_us": int(round(cfg.right_lock_us)),
                  "left_lock_deg": cfg.left_lock_deg,
                  "right_lock_deg": cfg.right_lock_deg}
        path = calibration.update("steering", values)
        self.get_logger().info(f"steering calibration saved to {path}")
        res.success, res.message = True, dumps(values)
        return res

    def _srv_steering_revert(self, _req, res):
        """Throw away unsaved slider changes: the YAML values, then the file."""
        result = self.set_parameters_atomically(
            [Parameter(name, Parameter.Type.DOUBLE, value)
             for name, value in self._yaml_steering.items()])
        if not result.successful:
            res.success, res.message = False, result.reason
            return res
        self._load_saved_steering()
        self.steer_cfg = self._steering_config()
        self.preview_pulse = None
        self.cmd_steer_fraction = 0.0
        self._write_steering(0.0)
        res.success = True
        res.message = dumps(self.steer_cfg.calibration(self.p.steering_channel))
        return res

    # ======================================================================
    # Inputs
    # ======================================================================
    def _on_drive(self, msg: DriveCommand) -> None:
        self.cmd_speed = max(-100.0, min(100.0, float(msg.speed)))
        self.cmd_steer_fraction = max(-1.0, min(1.0, float(msg.steer)))
        self.cmd_angle = geo.angle_for_fraction(self.steer_cfg, self.cmd_steer_fraction)
        travel = max(0.0, min(self.p.collision_nudge_max_m, float(msg.max_travel_m)))
        sign = (self.cmd_speed > 0) - (self.cmd_speed < 0)
        if travel and sign and self.encoders is not None:
            # The same nudge is resent every 100 ms; only a new one restarts.
            if self.nudge_start is None or sign != self.nudge_sign or travel != self.nudge_limit:
                self.nudge_start = self._mean_distance()
                self.nudge_sign, self.nudge_limit = sign, travel
            cap = self.p.collision_nudge_max_speed
            self.cmd_speed = max(-cap, min(cap, self.cmd_speed))
        else:
            self.nudge_start = None
            self.nudge_limit = 0.0
        self._accept(msg.source or "cmd_drive")

    def _nudge_remaining_cm(self) -> float | None:
        """What is left of the current nudge, or None when there is none."""
        if self.nudge_start is None:
            return None
        current = self._mean_distance()
        moved = 0.0 if current is None else abs(current - self.nudge_start)
        return max(0.0, self.nudge_limit - moved) * 100.0

    def _on_twist(self, msg: Twist) -> None:
        v = float(msg.linear.x)
        speed = v / self.p.top_speed_ms * 100.0 if self.p.top_speed_ms else 0.0
        angle = geo.angle_for_twist(self.steer_cfg, v, float(msg.angular.z))
        self.cmd_speed = max(-100.0, min(100.0, speed))
        if angle is not None:              # no forward motion: wheels stay put
            self.cmd_angle = geo.clamp(self.steer_cfg, angle)
        self.cmd_steer_fraction = None     # angle given directly
        self._accept("cmd_vel")

    def _on_power(self, sleeping: bool) -> None:
        """Asleep: brake, let the steering servo go limp (a held servo draws
        current for nothing), and skip the control loop. Awake: centre."""
        self.sleeping = sleeping
        self.cmd_speed = self.cmd_angle = 0.0
        self.cmd_steer_fraction = 0.0
        self.cmd_time = None
        self._output(0.0, 0.0)
        if sleeping:
            # Cancel, not just return early: every rclpy wake-up rebuilds the
            # wait set, which at 50 Hz and 600 MHz is real CPU.
            self.control_timer.cancel()
            if self.pwm is not None and self.p.steering_channel >= 0:
                self.pwm.release(self.p.steering_channel)
        else:
            self._last_odom = time.monotonic()
            self._last_counts = self.encoders.counts() if self.encoders else (0, 0)
            self.control_timer.reset()
            self._write_steering(0.0)
        self.get_logger().info("asleep: motors braked, steering released" if sleeping
                               else "awake")

    def _accept(self, source: str) -> None:
        if self.sleeping:
            # Ask for a wake and drop this command: the sensors are paused,
            # and the guards would refuse it anyway until they are back.
            # Not for a stop: the bridge sends one as it falls asleep, and if
            # it lands after the sleep message it used to wake the robot again.
            if self.cmd_speed or self.cmd_steer_fraction:
                self.wake_pub.publish(String(data=f"wake {source}"))
            self.cmd_speed = self.cmd_angle = self.cmd_steer_fraction = 0.0
            return
        self.cmd_source = source
        self.cmd_time = time.monotonic()
        self.timed_out = False
        self.preview_pulse = None
        self.drive()

    def _on_cliff_rear(self, msg: CliffState) -> None:
        self.cliff_rear = (msg, time.monotonic())

    def _on_cliff(self, msg: CliffState) -> None:
        self.cliff = (msg, time.monotonic())
        self._update_latch(msg)
        # Re-check straight away: this arrives every ~12 ms, and the reflex
        # should not wait for the next control tick.
        if not self.sleeping and (self.cmd_speed > 0 or self.output[0] > 0
                                  or self.output[1] > 0):
            self.drive()

    def _on_range(self, which: str, msg: Range) -> None:
        self.ranges[which] = (msg, time.monotonic())

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = (msg, time.monotonic())

    def _on_imu(self, msg: Imu) -> None:
        self.imu = (msg, time.monotonic())

    # ======================================================================
    # The choke point
    # ======================================================================
    def drive(self) -> None:
        """Apply the current command through every guard.

        The steering is set even when the throttle is refused. Turning the
        front wheels does not move the car, and the escape from a refusal
        (reverse out, on a lock) needs them pointing the right way first.
        """
        if self.preview_pulse is not None:
            self._output(0.0, 0.0)          # calibration preview holds the servo
            return
        angle = self._held_heading_angle()
        angle = self._write_steering(angle)
        cap = geo.speed_cap(self.steer_cfg, angle, self.p.max_speed, self.p.speed_at_lock)
        speed = max(-cap, min(cap, self.cmd_speed))
        remaining = self._nudge_remaining_cm()
        if remaining is not None and remaining <= 0.0:
            speed = 0.0                     # the nudge has gone its distance
        reason = self._guard(speed)
        if reason:
            speed = 0.0
        elif speed and self.boost and remaining is None:
            speed = math.copysign(min(100.0, abs(speed) + self.boost), speed)
        if reason != self.refused:
            if reason:
                self.get_logger().warning(f"drive refused ({self.cmd_source}): {reason}")
            self.refused = reason
        self._output(*geo.split(self.steer_cfg, speed, angle))

    def _guard(self, speed: float) -> str:
        """Why a command at this signed centreline speed is refused, or ''."""
        try:
            return (self._cliff_blocks(speed) or self._rear_cliff_blocks(speed)
                    or self._collision_blocks(speed)
                    or self._stall_blocks(speed))
        except Exception as exc:
            # Fail open so a broken guard cannot immobilise the robot -- but
            # say so. A guard that never fires looks identical to a guard
            # that is working unless it complains.
            if str(exc) != self._guard_error:
                self._guard_error = str(exc)
                self.get_logger().error(f"guard failed, NOT protected: {exc}")
            return ""

    # -- cliff -------------------------------------------------------------
    def _update_latch(self, msg: CliffState) -> None:
        """Once tripped, the cliff stays tripped until the encoders show the
        car has reversed away.

        Braking from the reflex leaves the beam on the boundary, where
        readings straddle the threshold and the sensor clears itself; then
        repeated forward presses walk the car over the edge a few cm at a
        time. So the latch sets on the FIRST low reading, and only backing
        off releases it -- the car cannot spin, and the outer wheel of an
        arc says nothing about having turned away from the edge.
        """
        if msg.bypassed:
            if self.latched:
                self.get_logger().warning("cliff latch dropped: guard bypassed on low battery")
            self.latched = False
            self.latch_mark = None
            return
        if msg.below and not self.latched:
            self.latched = True
            self.latch_mark = self._mean_distance()
            self.latched_at = time.monotonic()
            self.get_logger().warning(f"cliff latched at {msg.voltage:.3f} V "
                                      f"(threshold {msg.threshold:.2f})")
        elif self.latched and not msg.detected and not msg.below and self._moved_away():
            self.latched = False
            self.latch_mark = None
            self.get_logger().info("cliff latch released: the car has backed away")

    def _moved_away(self) -> bool:
        if self.latch_mark is None:
            # No encoders: a long timer, and only while the sensor sees floor.
            return time.monotonic() - self.latched_at > self.p.cliff_latch_fallback_s
        current = self._mean_distance()
        return current is not None and self.latch_mark - current >= self.p.cliff_clear_reverse_m

    def _cliff_reason(self, msg: CliffState) -> str:
        if msg.detected:
            return "cliff ahead"
        if self.latched:
            return (f"cliff latch held -- reverse {self.p.cliff_clear_reverse_m * 100:.0f} cm "
                    "or send cliffReset")
        return msg.fault or "cliff ahead"

    def _rear_cliff_blocks(self, speed: float) -> str:
        """Reverse only, and only on a confirmed drop behind from a calibrated sensor."""
        if self.p.guards_off or not self.p.cliff_rear_guard or speed >= 0 or self.cliff_rear is None:
            return ""
        msg, at = self.cliff_rear
        if time.monotonic() - at > self.p.cliff_stale_s or not msg.healthy:
            return ""
        return "cliff behind" if msg.detected or msg.below else ""

    def _cliff_blocks(self, speed: float) -> str:
        """Forward only: reversing is never blocked, it is the only way away
        from an edge on this car. A single reading below the threshold is
        enough -- refusing on a stray sample costs nothing; letting one
        through at a table edge costs the robot."""
        if self.p.guards_off or not self.p.cliff_guard or speed <= 0:
            return ""
        if self.cliff is None or time.monotonic() - self.cliff[1] > self.p.cliff_stale_s:
            return "cliff sensor silent -- cannot see the floor"
        msg = self.cliff[0]
        if msg.bypassed:
            return ""                       # owner's choice: see CliffState.bypassed
        if not msg.healthy:
            return msg.fault or "cliff sensor unhealthy"
        if msg.detected or msg.below or self.latched:
            return self._cliff_reason(msg)
        return ""

    def _srv_cliff_reset(self, _req, res):
        """For when the car has been picked up and moved, so the encoders
        never saw it back away from the edge."""
        self.latched = False
        self.latch_mark = None
        self.get_logger().info("cliff latch cleared by hand")
        res.success, res.message = True, "cliff latch cleared"
        return res

    # -- collision ---------------------------------------------------------
    def _stopping_cm(self, speed: float) -> float:
        return guards.stopping_cm(speed, self.p.collision_top_speed_cms,
                                  self.p.collision_brake_cm, self.p.collision_sensor_latency_s)

    def _on_static_yaw(self, frame: str, yaw: float) -> None:
        if frame == self.p.lidar_guard_laser_frame:
            self.laser_yaw = yaw

    def _laser_yaw(self) -> float:
        return self.laser_yaw or 0.0       # 0 until robot_state_publisher is up

    def _lidar_clearance_cm(self, speed: float) -> float | None:
        """Nearest lidar return in the path, as bumper clearance in cm.

        None means "not looking" -- disabled or a stale scan -- and the caller
        must not read that as clear.
        """
        if not self.p.lidar_guard_enabled or self.scan is None:
            return None
        msg, received = self.scan
        if time.monotonic() - received > self.p.lidar_guard_stale_s:
            return None
        lidar_x = self.p.lidar_guard_lidar_x_m
        travel = guards.path_clearance_m(
            scan_geometry.robot_points(msg, self._laser_yaw()), speed > 0, self.angle,
            self.p.wheelbase_m, lidar_x,
            front_x_m=lidar_x + self.p.lidar_guard_front_overhang_m,
            rear_x_m=lidar_x - self.p.lidar_guard_rear_overhang_m,
            half_width_m=self.p.lidar_guard_body_half_width_m + self.p.lidar_guard_side_margin_m,
            lookahead_m=self.p.lidar_guard_lookahead_m)
        if travel is None:
            return float(msg.range_max) * 100.0       # looking, and nothing in the path
        return travel * 100.0

    def _collision_blocks(self, speed: float) -> str:
        """Refuse to drive into something the sonar or lidar can see.

        Forward checks the front sonar, reverse the rear. A sonar with no
        trustworthy reading blocks that direction, with one exception: one
        pinned at max range ("no echo", +inf on the topic). That reads
        exactly like open floor, so failing closed on it would strand the
        car in the middle of an empty room. The two sensors fail on
        different things -- ultrasound bounces off an angled wall, the lidar
        looks straight through glass -- so whichever reports the SMALLER
        clearance wins, and either one can stop the car.
        """
        if self.p.guards_off or not self.p.collision_guard or speed == 0:
            return ""
        which = "front" if speed > 0 else "rear"
        limit = self.p.collision_min_cm + self._stopping_cm(speed)
        remaining = self._nudge_remaining_cm()
        if remaining is not None:
            limit = min(limit, guards.nudge_room_cm(remaining, speed, self.p.collision_brake_cm,
                                                    self.p.collision_nudge_margin_cm))
        lidar_cm = self._lidar_clearance_cm(speed)

        if which == "rear" and not self.p.collision_rear_sonar:
            sonar = "not fitted"
        else:
            cached = self.ranges[which]
            if cached is None or time.monotonic() - cached[1] > self.p.collision_range_stale_s:
                sonar = "silent"
            else:
                value = cached[0].range
                sonar = "no echo" if math.isinf(value) else ("silent" if math.isnan(value)
                                                            else value * 100.0)
                echo = self.floor_echo[which]
                if isinstance(sonar, float) and echo is not None and \
                        abs(sonar - echo) <= self.p.collision_echo_band_cm:
                    sonar = "floor echo"                 # the lidar alone decides
        if sonar == "silent" or (sonar == "no echo" and self.p.collision_block_on_fault):
            # A working lidar covers for a sonar that cannot see: that is the
            # point of having two. Only stop when the lidar is not looking.
            if lidar_cm is None:
                return f"{which} sonar unusable ({sonar}) and no lidar"
        elif isinstance(sonar, float):
            setback = getattr(self.p, f"collision_{which}_sonar_setback_cm")
            if sonar <= limit + setback:
                return f"{which} obstacle at {sonar:.0f} cm (limit {limit + setback:.0f})"
        if lidar_cm is not None and lidar_cm <= limit:
            return f"{which} obstacle at {lidar_cm:.0f} cm by lidar (limit {limit:.0f})"
        return ""

    # -- stall ---------------------------------------------------------------
    def _update_stall(self, now: float) -> None:
        """Wheels driven but the car not moving means something is in the way.

        Nothing on this car sees an obstacle below ~12 cm and the lidar is
        blind to glass, so the beams can all report clear while the bumper
        is hard against a doorsill. The encoders catch every one of those.
        """
        if self.stalled:
            # Held until the driver lets go or asks for the other direction,
            # so a stall guard does not ram the obstacle again every second.
            wanted = (self.cmd_speed > 0) - (self.cmd_speed < 0)
            if wanted != self._stall_direction:
                self.stalled = False
                self._driving_since = None
            return
        moving = max(abs(self.output[0]), abs(self.output[1]))
        travelled = self._mean_distance()
        direction = 1 if (self.output[0] + self.output[1]) > 0 else -1
        if travelled is None or moving < self.p.stall_min_speed:
            self._driving_since = None
            self._stall_mark = None
            return
        if self._driving_since is None or direction != self._stall_direction:
            self._driving_since = now
            self._stall_direction = direction
            self._stall_mark = (travelled, now)
            return
        if now - self._driving_since < self.p.stall_grace_s:
            self._stall_mark = (travelled, now)
            return
        boosting = self._boost_allowed and self.boost < self.p.stall_boost_max - 0.5
        if boosting or abs(travelled - self._stall_mark[0]) >= self.p.stall_min_travel_m:
            self._stall_mark = (travelled, now)   # the window starts at full boost
        elif now - self._stall_mark[1] >= self.p.stall_window_s:
            self.stalled = True
            self.get_logger().warning("stalled: wheels driving but the car is not moving -- "
                                      "something below the sensors is in the way")

    def _clearance_cm(self, speed: float) -> float | None:
        """Free space in the driving direction by sonar and lidar, the
        smaller wins; None when neither is reading."""
        which = "front" if speed > 0 else "rear"
        found = []
        lidar_cm = self._lidar_clearance_cm(speed)
        if lidar_cm is not None:
            found.append(lidar_cm)
        cached = self.ranges[which]
        if (cached is not None and time.monotonic() - cached[1] <= self.p.collision_range_stale_s
                and not math.isnan(cached[0].range)):
            setback = getattr(self.p, f"collision_{which}_sonar_setback_cm")
            found.append(math.inf if math.isinf(cached[0].range)
                         else cached[0].range * 100.0 - setback)
        return min(found) if found else None

    def _update_boost(self, now: float, dt: float) -> None:
        speed = 0.0 if self.refused else self.cmd_speed
        if (not self.p.stall_boost_max or not speed or self.stalled
                or self.encoders is None or self._driving_since is None):
            self.boost = 0.0
            self._boost_allowed = False
            return
        clear = self._clearance_cm(speed)
        self._boost_allowed = clear is not None and clear >= self.p.stall_boost_clear_cm
        v_left, v_right = self._wheel_speeds()
        v = abs(v_left + v_right) / 2.0
        step = self.p.stall_boost_rate * dt
        if (self._boost_allowed and now - self._driving_since >= self.p.stall_grace_s
                and v < self.p.stall_boost_below_ms):
            self.boost = min(self.p.stall_boost_max, self.boost + step)
        elif not self._boost_allowed or v >= 2 * self.p.stall_boost_below_ms:
            self.boost = max(0.0, self.boost - step)

    def _sonar_cm(self, which: str) -> float | None:
        cached = self.ranges[which]
        if cached is None or time.monotonic() - cached[1] > self.p.collision_range_stale_s:
            return None
        value = cached[0].range
        return value * 100.0 if math.isfinite(value) else None

    def _update_floor_echo(self) -> None:
        travelled = self._mean_distance()
        moving = (self.output[0] + self.output[1]) / 2.0
        for which, toward in (("front", 1.0), ("rear", -1.0)):
            value = self._sonar_cm(which)
            echo = self.floor_echo[which]
            if echo is not None and (value is None or
                                     abs(value - echo) > self.p.collision_echo_band_cm):
                self.floor_echo[which] = None
                self.get_logger().info(f"{which} sonar reading changed "
                                       f"({'no echo' if value is None else f'{value:.0f} cm'}): "
                                       "trusting it again")
            if (travelled is None or value is None or moving * toward <= 0
                    or not self.p.collision_echo_min_cm <= value <= self.p.collision_echo_max_cm):
                self._echo_ref[which] = None
                continue
            lidar = self._lidar_clearance_cm(toward)
            if lidar is None or lidar < value + 10.0:
                self._echo_ref[which] = None            # the lidar sees something there too
                continue
            ref = self._echo_ref[which]
            if ref is None or abs(value - ref[1]) > self.p.collision_echo_hold_cm:
                self._echo_ref[which] = (travelled, value)
                continue
            if self.floor_echo[which] is None and \
                    abs(travelled - ref[0]) >= self.p.collision_echo_learn_m:
                self.floor_echo[which] = ref[1]
                self.get_logger().warning(
                    f"{which} sonar held {ref[1]:.0f} cm while the car moved "
                    f"{abs(travelled - ref[0]) * 100:.0f} cm toward it, lidar clear: floor echo, "
                    "ignoring it until it changes")

    def _stall_blocks(self, speed: float) -> str:
        if self.p.guards_off or not self.p.stall_guard or not self.stalled or not speed:
            return ""
        if (1 if speed > 0 else -1) == self._stall_direction:
            return "stalled against something the sensors cannot see -- try the other way"
        return ""

    # -- heading hold --------------------------------------------------------
    def _held_heading_angle(self) -> float:
        """The commanded angle, or a gyro-trimmed one when heading hold is on.

        OFF by default and not because it is untuned: the PCA9685 is 12-bit
        at 50 Hz, so one step is 4.88 us, and this linkage is only 15-24
        us/deg. The finest steering change available moves the car's
        curvature by 1.3-2.0 deg/m against a 1.6 deg/m drift, so the loop can
        only bang past the target both ways (closed-loop runs drifted 3/8/18
        cm where open loop stayed within 1-3 cm). Needs finer steering or a
        mechanical fix first -- see docs/ros2-migration.md.
        """
        if (not self.p.heading_hold_enabled or self.cmd_steer_fraction != 0.0
                or abs(self.cmd_speed) < self.p.heading_hold_min_speed
                or self.imu is None or time.monotonic() - self.imu[1] > self.p.imu_stale_s):
            self.hold_integral = (self.p.heading_hold_trim_deg / self.p.heading_hold_ki
                                  if self.p.heading_hold_ki else 0.0)
            self.hold_correction = self.p.heading_hold_trim_deg
            return self.cmd_angle
        return self.hold_correction

    def _update_heading_hold(self, dt: float) -> None:
        if not self.p.heading_hold_enabled or self.imu is None:
            return
        rate = math.degrees(self.imu[0].angular_velocity.z)
        alpha = self.p.heading_hold_smoothing
        self.hold_yaw = alpha * rate + (1.0 - alpha) * self.hold_yaw
        yaw = self.hold_yaw if abs(self.hold_yaw) >= self.p.heading_hold_deadband_dps else 0.0
        # Positive gyro Z is a leftward yaw; countering it means steering
        # right, a negative angle. Getting this backwards makes the loop
        # positive feedback. Reversing flips the geometry.
        error = -yaw if self.cmd_speed >= 0 else yaw
        clamp = self.p.heading_hold_max_deg
        ki = self.p.heading_hold_ki
        self.hold_integral += error * dt
        if ki:
            self.hold_integral = max(-clamp / ki, min(clamp / ki, self.hold_integral))
        correction = self.p.heading_hold_kp * error + ki * self.hold_integral
        self.hold_correction = max(-clamp, min(clamp, correction))

    # ======================================================================
    # Outputs
    # ======================================================================
    def _servo_pulse(self, pulse: float) -> None:
        if self.pwm is None or self.p.steering_channel < 0:
            return
        try:
            self.pwm.set_pulse_us(self.p.steering_channel, pulse)
        except OSError as exc:
            self.get_logger().error(f"steering write failed: {exc}", throttle_duration_sec=5.0)

    def _write_steering(self, angle: float) -> float:
        angle = geo.clamp(self.steer_cfg, angle)
        self._servo_pulse(geo.pulse_us(self.steer_cfg, angle))
        self.angle = angle
        return angle

    def _set_port(self, port: int, throttle: float) -> None:
        """Drive one motor port. The HAT V3's H-bridge takes direct PWM duty
        on each half: forward IN1=speed IN2=0, reverse IN1=0 IN2=speed,
        brake BOTH FULL. Both low is coast -- getting that backwards made
        every stop free-wheel, and the old tank slid ~61 cm instead of ~8."""
        channels = self.p.motor_channels
        in1, in2 = channels[(port - 1) * 2], channels[(port - 1) * 2 + 1]
        throttle = max(-1.0, min(1.0, throttle))
        full = 4095
        if throttle > 0:
            self.pwm.set_duty(in1, int(full * throttle))
            self.pwm.set_duty(in2, 0)
        elif throttle < 0:
            self.pwm.set_duty(in1, 0)
            self.pwm.set_duty(in2, int(full * -throttle))
        else:
            self.pwm.set_duty(in1, full)
            self.pwm.set_duty(in2, full)

    def _output(self, left: float, right: float) -> None:
        """Write the rear-wheel commands. Unguarded: only drive() and the
        stop paths call this."""
        left = _apply_trim(left, self.p.motor_left_trim)
        right = _apply_trim(right, self.p.motor_right_trim)
        self.output = (left, right)
        if self.pwm is None:
            return
        left_throttle = _scale(left, self.p.motor_deadband)
        right_throttle = _scale(right, self.p.motor_deadband)
        if self.p.motor_left_invert:
            left_throttle = -left_throttle
        if self.p.motor_right_invert:
            right_throttle = -right_throttle
        try:
            self._set_port(self.p.motor_left_port, left_throttle)
            self._set_port(self.p.motor_right_port, right_throttle)
        except OSError as exc:
            self.get_logger().error(f"motor write failed: {exc}", throttle_duration_sec=5.0)

    def _srv_coast(self, _req, res):
        """Release the H-bridge completely; the rear wheels free-wheel until
        the next command."""
        self.cmd_speed = 0.0
        self.cmd_time = None
        self.output = (0.0, 0.0)
        if self.pwm is not None:
            channels = self.p.motor_channels
            for port in (self.p.motor_left_port, self.p.motor_right_port):
                for channel in channels[(port - 1) * 2:(port - 1) * 2 + 2]:
                    self.pwm.release(channel)
        res.success, res.message = True, "coasting"
        return res

    # ======================================================================
    # Periodic work
    # ======================================================================
    def _tick(self) -> None:
        if self.sleeping:
            return
        now = time.monotonic()
        dt = min(0.2, now - self._last_odom)
        self._last_odom = now
        self._update_odometry(now, dt)
        self._update_boost(now, dt)
        self._update_floor_echo()
        self._update_stall(now)
        self._update_heading_hold(dt)

        # Watchdog: commands must keep coming. A dropped Wi-Fi link, a
        # crashed behaviour or a dead bridge must not leave the car driving.
        if (self.cmd_time is not None and not self.timed_out
                and now - self.cmd_time > self.p.cmd_timeout_s):
            self.timed_out = True
            if self.cmd_speed or self.cmd_angle:
                self.get_logger().info(f"command from {self.cmd_source} timed out: "
                                       "stopping and centring")
            self.cmd_speed = 0.0
            self.cmd_angle = 0.0
            self.cmd_steer_fraction = 0.0
        if self.cmd_time is not None:
            self.drive()

    def _mean_distance(self) -> float | None:
        if self.encoders is None:
            return None
        left, right = self.encoders.counts()
        return (left / self.p.encoder_counts_per_m_left
                + right / self.p.encoder_counts_per_m_right) / 2.0

    def _wheel_speeds(self) -> tuple[float, float]:
        if len(self._history) < 2:
            return 0.0, 0.0
        now, left_now, right_now = self._history[-1]
        cutoff = now - self.p.encoder_speed_window_s
        then, left_then, right_then = self._history[0]
        for entry in reversed(self._history):
            if entry[0] <= cutoff:
                then, left_then, right_then = entry
                break
        span = now - then
        if span <= 0:
            return 0.0, 0.0
        return (left_now - left_then) / span, (right_now - right_then) / span

    def _update_odometry(self, now: float, dt: float) -> None:
        if self.encoders is None:
            self.heading_source = "none"
            return
        counts = self.encoders.counts()
        left_m = counts[0] / self.p.encoder_counts_per_m_left
        right_m = counts[1] / self.p.encoder_counts_per_m_right
        d_left = (counts[0] - self._last_counts[0]) / self.p.encoder_counts_per_m_left
        d_right = (counts[1] - self._last_counts[1]) / self.p.encoder_counts_per_m_right
        self._last_counts = counts
        self._history.append((now, left_m, right_m))
        step = (d_left + d_right) / 2.0
        v_left, v_right = self._wheel_speeds()
        v = (v_left + v_right) / 2.0

        if self.imu is not None and now - self.imu[1] <= self.p.imu_stale_s:
            rate = self.imu[0].angular_velocity.z          # sign fixed in the IMU node
            if abs(math.degrees(rate)) < self.p.odom_gyro_deadband_dps:
                rate = 0.0                                  # stops drift while parked
            self.heading_source = "gyro"
        elif self.p.wheelbase_m:
            rate = v * math.tan(math.radians(self.angle)) / self.p.wheelbase_m
            self.heading_source = "steering (IMU unavailable)"
        else:
            rate = 0.0
            self.heading_source = "none"

        mid = self.theta + rate * dt / 2.0
        self.x += step * math.cos(mid)
        self.y += step * math.sin(mid)
        self.theta = (self.theta + rate * dt + math.pi) % (2 * math.pi) - math.pi
        self.travelled += abs(step)

        # Integrate every control tick, publish at odom.publish_hz: every
        # message costs each Python subscriber real CPU, and 20 Hz is plenty
        # for anything downstream (slam_toolbox, rviz, nav2).
        if now - self._last_odom_pub < 1.0 / self.p.odom_publish_hz:
            return
        self._last_odom_pub = now
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.theta / 2.0), math.cos(self.theta / 2.0)
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.p.odom_frame_id
        odom.child_frame_id = self.p.base_frame_id
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = rate
        for i, value in ((0, 0.01), (7, 0.01), (14, 1e6), (21, 1e6), (28, 1e6), (35, 0.02)):
            odom.pose.covariance[i] = value
            odom.twist.covariance[i] = value
        self.odom_pub.publish(odom)

        if self.p.odom_publish_tf:
            t = TransformStamped()
            t.header = odom.header
            t.child_frame_id = self.p.base_frame_id
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation.z = qz
            t.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(t)

        radius = self.p.wheel_radius_m
        joints = JointState()
        joints.header.stamp = stamp
        joints.name = ["rear_left_wheel_joint", "rear_right_wheel_joint"]
        joints.position = [left_m / radius, right_m / radius]
        joints.velocity = [v_left / radius, v_right / radius]
        self.joint_pub.publish(joints)

    def _srv_odom_reset(self, _req, res):
        self.x = self.y = self.theta = 0.0
        self.travelled = 0.0
        res.success, res.message = True, "odometry zeroed"
        return res

    def _publish_status(self) -> None:
        now = time.monotonic()
        counts = self.encoders.counts() if self.encoders else (0, 0)
        skipped = ((self.encoders.left.skipped, self.encoders.right.skipped)
                   if self.encoders else (0, 0))
        v_left, v_right = self._wheel_speeds()
        cliff_msg = self.cliff[0] if self.cliff else None
        status = {
            "motors": {"left": round(self.output[0], 1), "right": round(self.output[1], 1),
                       "steer_deg": round(self.angle, 1), "refused": self.refused},
            "command": {"speed": round(self.cmd_speed, 1), "source": self.cmd_source,
                        "age": round(now - self.cmd_time, 2) if self.cmd_time else None,
                        "timed_out": self.timed_out},
            "steering": self.steer_cfg.calibration(self.p.steering_channel),
            "pwm": {"available": self.pwm is not None, "error": self.pwm_error},
            "encoders": {
                "available": self.encoders is not None,
                "blocked": {} if self.encoders else self.encoder_blocked,
                "counts": {"left": counts[0], "right": counts[1]},
                "skipped": {"left": skipped[0], "right": skipped[1]},
                "distance_m": {"left": round(counts[0] / self.p.encoder_counts_per_m_left, 4),
                               "right": round(counts[1] / self.p.encoder_counts_per_m_right, 4)},
                "speed_ms": {"left": round(v_left, 3), "right": round(v_right, 3),
                             "centre": round((v_left + v_right) / 2.0, 3)},
            },
            "odometry": {"available": self.encoders is not None,
                         "fault": "" if self.encoders else "encoders unavailable",
                         "heading_source": self.heading_source,
                         "x": round(self.x, 3), "y": round(self.y, 3),
                         "heading_deg": round(math.degrees(self.theta), 1),
                         "distance_m": round(self.travelled, 2)},
            "guards_off": bool(self.p.guards_off),
            "cliff": {"latched": self.latched, "guard": bool(self.p.cliff_guard),
                      "blocks_forward": bool(self._cliff_blocks(1.0)),
                      "reason": self._cliff_blocks(1.0)},
            "stalled": self.stalled,
            "floor_echo": {k: (None if v is None else round(v, 1))
                           for k, v in self.floor_echo.items()},
            # What the lidar guard sweeps along the path, so planners can test
            # a path the same way the guard will before asking to drive it.
            "geometry": {
                "lock_deg": list(geo.limits(self.steer_cfg)),
                "wheelbase_m": self.p.wheelbase_m,
                "lidar_x_m": self.p.lidar_guard_lidar_x_m,
                "front_x_m": self.p.lidar_guard_lidar_x_m + self.p.lidar_guard_front_overhang_m,
                "rear_x_m": self.p.lidar_guard_lidar_x_m - self.p.lidar_guard_rear_overhang_m,
                "half_width_m": (self.p.lidar_guard_body_half_width_m
                                 + self.p.lidar_guard_side_margin_m),
            },
            "boost": round(self.boost, 1),
            "sleeping": self.sleeping,
            "drive_loop": {"enabled": self.p.heading_hold_enabled,
                           "correction": round(self.hold_correction, 2),
                           "yaw_rate": round(self.hold_yaw, 2)},
            "laser_yaw_deg": None if self.laser_yaw is None else round(math.degrees(self.laser_yaw), 1),
        }
        level, message = OK, "ok"
        if self.pwm is None:
            level, message = ERROR, self.pwm_error
        elif self.encoders is None:
            level, message = WARN, f"encoders: {self.encoder_blocked}"
        elif cliff_msg is None:
            level, message = WARN, "no cliff readings"
        self.status.publish(status, level, message)

    def shutdown(self) -> None:
        """Brake, then centre: a stopped process leaves the servo holding its
        last angle, and the next start would begin mid-turn."""
        try:
            self._output(0.0, 0.0)
            self._write_steering(0.0)
        except Exception:
            pass
        if self.encoders is not None:
            self.encoders.close()


def main(args=None) -> None:
    run(BaseNode, args)


if __name__ == "__main__":
    main()
