"""
Camera gimbal: pan (PCA9685 channel 2) and tilt (channel 4).

One loop owns both channels, steps them toward their targets at a set rate
and writes straight to the shared chip. The original Adeept firmware ran a
thread per servo, each with its own PCA9685 object, and rebuilt a servo
object on every angle write -- which is why the arm stuttered.

Commands arrive on /gimbal/cmd (walle_interfaces/GimbalCommand):
    JOG       hold-to-move, as the web UI's arrow keys do
    MOVE      go to an absolute angle at a set speed
    RELATIVE  nudge, as the camera trackers do every frame
    HOME / STOP / TRIM

The steering servo is on the same chip (channel 3) but belongs to the base
node; this node never writes it.

Note the lidar self mask depends on where the gimbal points -- moving the
camera invalidated it once already. Sweep the gimbal while measuring it.
"""

from __future__ import annotations

import math
import time

from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
from rclpy.node import Node

from walle_interfaces.msg import GimbalCommand

from . import calibration
from .drivers import i2c, pca9685
from .node_util import ERROR, OK, StatusPublisher, declare, run, watch_power_mode

DEFAULTS = {
    "i2c_bus": 1,
    "pca9685_address": 0x5F,
    "pwm_frequency": 50,
    "servo_min_us": 500.0,
    "servo_max_us": 2400.0,
    "servo_range_deg": 180.0,
    "pan.channel": 2,
    "pan.direction": -1,
    "pan.min_deg": 0.0,
    "pan.max_deg": 180.0,
    "pan.home_deg": 90.0,
    # Go limp after standing still this long (0 = always hold). A held servo
    # that hums at rest is fighting its own deadband; pan carries no load,
    # so letting go loses nothing. The next move drives it again.
    "pan.idle_release_s": 2.0,
    "tilt.channel": 4,
    "tilt.direction": -1,
    "tilt.min_deg": 40.0,
    "tilt.max_deg": 160.0,
    "tilt.home_deg": 90.0,
    "tilt.idle_release_s": 2.0,    # same; if the camera droops when it lets go, set 0
    "jog_speed": 70.0,          # deg/s
    # A jog not refreshed within this long stops by itself. The web UI resends
    # a held button every 0.5 s, so a lost "stop" can't run the head to its end.
    "jog_timeout_s": 1.2,
    "move_speed": 120.0,
    "rate_hz": 50.0,
    "status_hz": 2.0,
}

AXES = ("pan", "tilt")


class Axis:
    def __init__(self, name: str, channel: int, direction: int, low: float, high: float,
                 home: float, idle_release_s: float = 0.0) -> None:
        self.name = name
        self.channel = channel
        self.direction = direction
        self.low, self.high = low, high
        self.home = self.clamp(home)
        self.angle = self.home
        self.target = self.home
        self.speed = 0.0
        self.jog = 0.0
        self.jog_at = 0.0          # when the running jog was last refreshed
        self.idle_release_s = float(idle_release_s)
        self.still_since = time.monotonic()   # last time it was driven to a new angle
        self.released = False

    def clamp(self, angle: float) -> float:
        return max(self.low, min(self.high, float(angle)))


class GimbalNode(Node):
    def __init__(self) -> None:
        super().__init__("gimbal")
        self.p = declare(self, DEFAULTS)
        saved = calibration.read().get("servo_home", {})
        self.axes: dict[str, Axis] = {}
        for name in AXES:
            channel = getattr(self.p, f"{name}_channel")
            home = float(saved.get(str(channel), getattr(self.p, f"{name}_home_deg")))
            low, high = self._saved_limits(name)
            self.axes[name] = Axis(name, channel, getattr(self.p, f"{name}_direction"),
                                   low, high, home, getattr(self.p, f"{name}_idle_release_s"))
        self.unlocked = False

        i2c.configure(self.p.i2c_bus)
        self.pwm = None
        self.error = ""
        try:
            self.pwm = pca9685.device(self.p.pca9685_address, self.p.pwm_frequency)
            for axis in self.axes.values():          # snap home at start, no ramp
                self._write(axis, axis.angle)
        except OSError as exc:
            self.error = f"PCA9685 at 0x{self.p.pca9685_address:02X}: {exc}"
            self.get_logger().error(self.error)

        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.status = StatusPublisher(self, "pan/tilt servos")
        self.create_subscription(GimbalCommand, "/gimbal/cmd", self._on_cmd, 10)
        self.create_subscription(String, "/gimbal/limit", self._on_limit, 10)
        self.create_service(Trigger, "~/save_home", self._srv_save_home)
        self.create_service(Trigger, "~/reset_home", self._srv_reset_home)
        self._previous = time.monotonic()
        self._last_joint_angles = None
        self._last_joint_pub = 0.0
        self.tick_timer = self.create_timer(1.0 / self.p.rate_hz, self._tick)
        # Full rate only while a servo is moving; settled, the loop idles at
        # 1 Hz (the joint keep-alive) and any command kicks it straight back.
        self._fast_ns = self.tick_timer.timer_period_ns
        self._fast = True
        self._asleep = False
        # Asleep both servos go limp (a held servo draws current for nothing
        # while the robot charges) and the 50 Hz loop stops; on wake they are
        # driven back to where they were.
        watch_power_mode(self, self._on_power)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _on_power(self, sleeping: bool) -> None:
        self._asleep = sleeping
        if sleeping:
            self.tick_timer.cancel()
            for axis in self.axes.values():
                axis.jog = 0.0
                axis.target = axis.angle
                self._release(axis)
        else:
            for axis in self.axes.values():
                self._write(axis, axis.angle)      # hold again where it was
            self._fast = False
            self._kick()

    def _kick(self) -> None:
        """Something may move: back to full rate, starting now."""
        if self._asleep or (self._fast and not self.tick_timer.is_canceled()):
            return
        self._fast = True
        self._previous = time.monotonic()          # no giant dt on the first step
        self.tick_timer.timer_period_ns = self._fast_ns
        self.tick_timer.reset()

    # -- travel limits ---------------------------------------------------------
    # Set from the web UI by jogging to an edge and pressing "set left limit"
    # (etc.), saved to calibration.json -> gimbal_limits and applied at once.
    # Left/right/up/down are mapped onto min/max through each servo's
    # direction sign, so nobody has to know which end is which.
    MIN_SPAN_DEG = 10.0

    def _saved_limits(self, name: str) -> tuple[float, float]:
        saved = calibration.read().get("gimbal_limits", {}).get(name, {})
        low = float(saved.get("min", getattr(self.p, f"{name}_min_deg")))
        high = float(saved.get("max", getattr(self.p, f"{name}_max_deg")))
        return low, high

    @staticmethod
    def _toward_max(axis: Axis, side: str) -> bool:
        """Does jogging toward `side` raise this servo's angle? "left" and
        "up" are what lookleft/up jog toward: direction -1 times the sign."""
        first = side in ("left", "up")
        return (-axis.direction > 0) == first

    def _apply(self, axis: Axis, low: float, high: float) -> None:
        axis.low, axis.high = low, high
        axis.home = axis.clamp(axis.home)
        axis.target = axis.clamp(axis.target)

    def _save_axis(self, name: str, low: float, high: float) -> None:
        limits = calibration.read().get("gimbal_limits", {})
        limits[name] = {"min": round(low, 1), "max": round(high, 1)}
        calibration.update("gimbal_limits", limits)

    def _on_limit(self, msg: String) -> None:
        self._kick()
        word = msg.data.strip()
        if word in ("left", "right", "up", "down"):
            axis = self.axes["pan" if word in ("left", "right") else "tilt"]
            # The other end stays where it was saved -- not at the unlocked
            # full-travel edge while the range is unlocked.
            low, high = self._saved_limits(axis.name) if self.unlocked else (axis.low, axis.high)
            if self._toward_max(axis, word):
                high = axis.angle
            else:
                low = axis.angle
            if high - low < self.MIN_SPAN_DEG:
                self.get_logger().warning(
                    f"{word} limit at {axis.angle:.0f} deg leaves only {high - low:.0f} deg "
                    f"of {axis.name} travel -- not set")
                return
            if not self.unlocked:          # unlocked: takes effect on "lock"
                self._apply(axis, low, high)
            self._save_axis(axis.name, low, high)
            self.get_logger().info(f"{axis.name} {word} limit set at {axis.angle:.1f} deg")
        elif word == "unlock":
            # Full servo travel, NOT saved, so an edge beyond the current
            # limits can be reached. Watch it: the gimbal can hit the body.
            self.unlocked = True
            for axis in self.axes.values():
                axis.low, axis.high = 0.0, float(self.p.servo_range_deg)
        elif word == "lock":
            self.unlocked = False
            for axis in self.axes.values():
                self._apply(axis, *self._saved_limits(axis.name))
        elif word == "reset":
            self.unlocked = False
            data = calibration.read()
            data.pop("gimbal_limits", None)
            calibration.save(data)
            for axis in self.axes.values():
                self._apply(axis, *self._saved_limits(axis.name))
        else:
            self.get_logger().warning(f"unknown limit command: {word}")

    def limits(self) -> dict:
        """Saved limits by side, as the UI shows them (also while unlocked)."""
        def sides(axis, first, second):
            low, high = self._saved_limits(axis.name) if self.unlocked else (axis.low, axis.high)
            a, b = (high, low) if self._toward_max(axis, first) else (low, high)
            return {first: round(a, 1), second: round(b, 1)}
        return {"pan": sides(self.axes["pan"], "left", "right"),
                "tilt": sides(self.axes["tilt"], "up", "down"),
                "unlocked": self.unlocked}

    def _write(self, axis: Axis, angle: float) -> None:
        if self.pwm is None:
            return
        axis.still_since = time.monotonic()
        axis.released = False
        try:
            self.pwm.set_angle(axis.channel, angle, self.p.servo_min_us,
                               self.p.servo_max_us, self.p.servo_range_deg)
        except OSError as exc:
            self.get_logger().error(f"servo write failed: {exc}", throttle_duration_sec=5.0)

    def _release(self, axis: Axis) -> None:
        if self.pwm is None:
            return
        try:
            self.pwm.release(axis.channel)
        except OSError as exc:
            self.get_logger().error(f"servo release failed: {exc}", throttle_duration_sec=5.0)

    def _on_cmd(self, msg: GimbalCommand) -> None:
        self._kick()
        values = {"pan": msg.pan, "tilt": msg.tilt}
        if msg.mode == GimbalCommand.JOG:
            speed = msg.speed or self.p.jog_speed
            for name, axis in self.axes.items():
                direction = values[name]
                if math.isnan(direction):
                    continue
                if direction == 0:
                    axis.jog = 0.0
                    axis.target = axis.angle
                else:
                    axis.jog = (1 if direction > 0 else -1) * axis.direction * speed
                    axis.jog_at = time.monotonic()
        elif msg.mode in (GimbalCommand.MOVE, GimbalCommand.RELATIVE):
            speed = msg.speed or self.p.move_speed
            for name, axis in self.axes.items():
                value = values[name]
                if math.isnan(value) or (msg.mode == GimbalCommand.RELATIVE and value == 0):
                    continue
                axis.jog = 0.0
                base = axis.target if msg.mode == GimbalCommand.RELATIVE else 0.0
                axis.target = axis.clamp(base + value)
                axis.speed = speed
        elif msg.mode == GimbalCommand.HOME:
            for axis in self.axes.values():
                axis.jog = 0.0
                axis.target = axis.home
                axis.speed = msg.speed or self.p.move_speed
        elif msg.mode == GimbalCommand.STOP:
            for axis in self.axes.values():
                axis.jog = 0.0
                axis.target = axis.angle
        elif msg.mode == GimbalCommand.TRIM:
            for name, axis in self.axes.items():
                delta = values[name]
                if math.isnan(delta) or not delta:
                    continue
                axis.home = axis.clamp(axis.home + delta)
                axis.angle = axis.target = axis.home
                axis.jog = 0.0
                self._write(axis, axis.home)

    def _tick(self) -> None:
        now = time.monotonic()
        dt = min(0.1, now - self._previous)
        self._previous = now
        for axis in self.axes.values():
            if axis.jog and now - axis.jog_at > self.p.jog_timeout_s:
                axis.jog = 0.0                     # its "stop" never came
                axis.target = axis.angle
                self.get_logger().warning(f"{axis.name} jog not refreshed -- stopped",
                                          throttle_duration_sec=5.0)
            if axis.jog:
                new = axis.clamp(axis.angle + axis.jog * dt)
                axis.target = new
            else:
                if abs(axis.target - axis.angle) < 0.05:
                    continue
                step = (axis.speed or self.p.move_speed) * dt
                new = axis.angle + step if axis.target > axis.angle else axis.angle - step
                if (axis.target - axis.angle) * (axis.target - new) <= 0:
                    new = axis.target
            if abs(new - axis.angle) >= 0.05:
                axis.angle = new
                self._write(axis, new)
        for axis in self.axes.values():
            if (axis.idle_release_s > 0 and not axis.released and not axis.jog
                    and abs(axis.target - axis.angle) < 0.05
                    and now - axis.still_since >= axis.idle_release_s):
                self._release(axis)
                axis.released = True
        moving = any(a.jog or abs(a.target - a.angle) >= 0.05 for a in self.axes.values())
        if not moving and self._fast:
            self._fast = False
            self.tick_timer.timer_period_ns = 1_000_000_000
            self.tick_timer.reset()

        # Only when the camera moved, plus a 1 Hz keep-alive: a still gimbal
        # publishing at 50 Hz cost every /joint_states subscriber CPU.
        angles = tuple(round(a.angle, 1) for a in self.axes.values())
        if angles == self._last_joint_angles and now - self._last_joint_pub < 1.0:
            return
        self._last_joint_angles, self._last_joint_pub = angles, now
        joints = JointState()
        joints.header.stamp = self.get_clock().now().to_msg()
        joints.name = ["pan_joint", "tilt_joint"]
        # Joint zero is the HOME pose (looking straight ahead, trimmed and saved
        # with save_home), so radar and camera bearings need no offset of their
        # own. The direction sign makes positive pan look left and positive tilt
        # look down, as the URDF expects.
        joints.position = [math.radians((a.angle - a.home) * -a.direction)
                           for a in (self.axes["pan"], self.axes["tilt"])]
        self.joint_pub.publish(joints)

    def _srv_save_home(self, _req, res):
        self._kick()
        values = {str(a.channel): round(a.home, 1) for a in self.axes.values()}
        path = calibration.update("servo_home", values)
        for axis in self.axes.values():
            axis.target = axis.home
            axis.jog = 0.0
        res.success, res.message = True, f"saved to {path}"
        return res

    def _srv_reset_home(self, _req, res):
        self._kick()
        for axis in self.axes.values():
            axis.home = axis.clamp(90.0)
            axis.angle = axis.target = axis.home
            axis.jog = 0.0
            self._write(axis, axis.home)
        calibration.update("servo_home", {str(a.channel): a.home for a in self.axes.values()})
        res.success, res.message = True, "camera home reset to 90/90"
        return res

    def _publish_status(self) -> None:
        status = {
            "available": self.pwm is not None,
            "error": self.error,
            "servos": {a.name: round(a.angle, 1) for a in self.axes.values()},
            "servo_home": {str(a.channel): round(a.home, 1) for a in self.axes.values()},
            "channels": {a.name: a.channel for a in self.axes.values()},
            # Home as a /joint_states angle (deg, + = left / down): subtract it
            # from pan_joint to get the camera's bearing off straight ahead.
            "home_joint_deg": {a.name: round((a.home - 90.0) * -a.direction, 2)
                               for a in self.axes.values()},
            "directions": {a.name: a.direction for a in self.axes.values()},
            "limits": self.limits(),
        }
        self.status.publish(status, OK if self.pwm else ERROR, self.error or "ok")


def main(args=None) -> None:
    run(GimbalNode, args)


if __name__ == "__main__":
    main()
