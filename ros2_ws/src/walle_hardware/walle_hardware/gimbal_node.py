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
from std_srvs.srv import Trigger
from rclpy.node import Node

from walle_interfaces.msg import GimbalCommand

from . import calibration
from .drivers import i2c, pca9685
from .node_util import ERROR, OK, StatusPublisher, declare, run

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
    "tilt.channel": 4,
    "tilt.direction": -1,
    "tilt.min_deg": 40.0,
    "tilt.max_deg": 160.0,
    "tilt.home_deg": 90.0,
    "jog_speed": 70.0,          # deg/s
    "move_speed": 120.0,
    "rate_hz": 50.0,
    "status_hz": 2.0,
}

AXES = ("pan", "tilt")


class Axis:
    def __init__(self, name: str, channel: int, direction: int, low: float, high: float,
                 home: float) -> None:
        self.name = name
        self.channel = channel
        self.direction = direction
        self.low, self.high = low, high
        self.home = self.clamp(home)
        self.angle = self.home
        self.target = self.home
        self.speed = 0.0
        self.jog = 0.0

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
            self.axes[name] = Axis(name, channel, getattr(self.p, f"{name}_direction"),
                                   getattr(self.p, f"{name}_min_deg"),
                                   getattr(self.p, f"{name}_max_deg"), home)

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
        self.create_service(Trigger, "~/save_home", self._srv_save_home)
        self.create_service(Trigger, "~/reset_home", self._srv_reset_home)
        self._previous = time.monotonic()
        self.create_timer(1.0 / self.p.rate_hz, self._tick)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _write(self, axis: Axis, angle: float) -> None:
        if self.pwm is None:
            return
        try:
            self.pwm.set_angle(axis.channel, angle, self.p.servo_min_us,
                               self.p.servo_max_us, self.p.servo_range_deg)
        except OSError as exc:
            self.get_logger().error(f"servo write failed: {exc}", throttle_duration_sec=5.0)

    def _on_cmd(self, msg: GimbalCommand) -> None:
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

        joints = JointState()
        joints.header.stamp = self.get_clock().now().to_msg()
        joints.name = ["pan_joint", "tilt_joint"]
        # Joint zero is the servo's 90 deg; the direction sign makes positive
        # pan look left and positive tilt look down, as the URDF expects.
        joints.position = [math.radians((a.angle - 90.0) * -a.direction)
                           for a in (self.axes["pan"], self.axes["tilt"])]
        self.joint_pub.publish(joints)

    def _srv_save_home(self, _req, res):
        values = {str(a.channel): round(a.home, 1) for a in self.axes.values()}
        path = calibration.update("servo_home", values)
        for axis in self.axes.values():
            axis.target = axis.home
            axis.jog = 0.0
        res.success, res.message = True, f"saved to {path}"
        return res

    def _srv_reset_home(self, _req, res):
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
        }
        self.status.publish(status, OK if self.pwm else ERROR, self.error or "ok")


def main(args=None) -> None:
    run(GimbalNode, args)


if __name__ == "__main__":
    main()
