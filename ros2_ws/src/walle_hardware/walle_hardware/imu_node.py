"""
MPU6050 -> /imu/data (sensor_msgs/Imu), in the robot's own axes.

THE BOARD IS MOUNTED UPSIDE DOWN (measured 2026-10-28: roll sat at -178.5
on a level floor, and a quarter turn LEFT integrated to -84.5 deg). Rather
than flipping one axis, the mounting rotation is applied to the whole
vector here, once, at the source -- so every consumer (odometry, heading
hold, the steady-camera behaviour, the map recorder's tilt check) sees one
convention: x forward, y left, z up, positive yaw rate = turning LEFT.

Check that sign before trusting any heading, and before tuning anything
that closes a loop on it: a heading loop fed an inverted rate becomes
positive feedback and steers harder into the error. walle_tools' imu_level
asks you to turn the car left by hand and tells you if it reads wrong.

The level offsets (what pitch/roll read on a flat floor after the mounting
rotation) depend on how the board sits, so they come from calibration.json
and are measured with imu_level -- the old firmware's -1.37/-178.50 were
for the old mount and frame and are not carried over.

Orientation carries roll and pitch from a complementary filter. Yaw is not
observable without a magnetometer, so it is reported as 0 with a huge
covariance; heading comes from integrating the rate (the base node does).
"""

from __future__ import annotations

import math
import time

import numpy as np
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from rclpy.node import Node

from . import calibration
from .drivers import i2c
from .drivers.mpu6050 import MPU6050
from .node_util import ERROR, OK, SENSOR, StatusPublisher, declare, run, watch_power_mode

G = 9.80665

DEFAULTS = {
    "i2c_bus": 1,
    "address": 0x68,
    "rate_hz": 50.0,
    "frame_id": "imu_link",
    # Board orientation relative to base_link, degrees (roll, pitch, yaw).
    # 180 roll = upside down, which is how it was mounted on 2026-10-28.
    "mount_rpy_deg": [180.0, 0.0, 0.0],
    # Pitch/roll read on a level floor AFTER the mounting rotation.
    # Overridden by calibration.json -> imu; measure with imu_level.
    "pitch_offset_deg": 0.0,
    "roll_offset_deg": 0.0,
    "filter_alpha": 0.96,
    "bias_samples": 80,
    "status_hz": 2.0,
}


def _wrap180(degrees: float) -> float:
    """Fold back into -180..180: subtracting an offset near the +/-180
    discontinuity otherwise gives 357 for what is really -3."""
    return (degrees + 180.0) % 360.0 - 180.0


def rotation(roll_deg: float, pitch_deg: float, yaw_deg: float) -> np.ndarray:
    """Board -> body rotation matrix, ZYX (yaw, pitch, roll) convention."""
    r, p, y = (math.radians(v) for v in (roll_deg, pitch_deg, yaw_deg))
    rx = np.array([[1, 0, 0], [0, math.cos(r), -math.sin(r)], [0, math.sin(r), math.cos(r)]])
    ry = np.array([[math.cos(p), 0, math.sin(p)], [0, 1, 0], [-math.sin(p), 0, math.cos(p)]])
    rz = np.array([[math.cos(y), -math.sin(y), 0], [math.sin(y), math.cos(y), 0], [0, 0, 1]])
    return rz @ ry @ rx


class ImuNode(Node):
    def __init__(self) -> None:
        super().__init__("imu")
        self.p = declare(self, DEFAULTS)
        saved = calibration.read().get("imu", {})
        self.pitch_offset = float(saved.get("pitch_offset_deg", self.p.pitch_offset_deg))
        self.roll_offset = float(saved.get("roll_offset_deg", self.p.roll_offset_deg))
        self.mount = rotation(*self.p.mount_rpy_deg)

        i2c.configure(self.p.i2c_bus)
        self.sensor = MPU6050(self.p.address)
        self.bias = np.zeros(3)
        self.pitch = self.roll = 0.0
        self.raw_pitch = self.raw_roll = 0.0
        self.gyro = np.zeros(3)
        self.temperature = 0.0
        self.read_errors = 0
        self._previous = time.monotonic()

        self.pub = self.create_publisher(Imu, "/imu/data", SENSOR)
        self.status = StatusPublisher(self, f"MPU6050 at 0x{self.p.address:02X}")
        self.create_service(Trigger, "~/calibrate", self._srv_calibrate)
        if self.sensor.available:
            self.calibrate()
            self.timer = self.create_timer(1.0 / self.p.rate_hz, self._tick)
            watch_power_mode(self, self._on_power)
        else:
            self.get_logger().warning(f"IMU unavailable: {self.sensor.error}")
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _on_power(self, sleeping: bool) -> None:
        if sleeping:
            self.timer.cancel()
        else:
            self._previous = time.monotonic()      # no giant dt on the first step
            self.timer.reset()

    def _read_body(self):
        accel, gyro, temperature = self.sensor.read()
        return (self.mount @ np.array(accel),
                self.mount @ (np.array(gyro) - self.bias), temperature)

    def calibrate(self) -> str:
        """Gyro bias, averaged with the car standing still."""
        if not self.sensor.available:
            return self.sensor.error
        totals = np.zeros(3)
        for _ in range(self.p.bias_samples):
            try:
                _, gyro, _ = self.sensor.read()
            except OSError as exc:
                return str(exc)
            totals += np.array(gyro)
            time.sleep(0.005)
        self.bias = totals / self.p.bias_samples
        self.get_logger().info(f"gyro bias {np.round(self.bias, 3).tolist()} deg/s")
        return ""

    def _srv_calibrate(self, _req, res):
        error = self.calibrate()
        res.success, res.message = not error, error or "gyro bias measured -- keep the car still"
        return res

    def _tick(self) -> None:
        try:
            accel, gyro, self.temperature = self._read_body()
        except OSError:
            self.read_errors += 1
            return
        now = time.monotonic()
        dt = min(0.2, now - self._previous)
        self._previous = now
        ax, ay, az = accel
        self.raw_pitch = math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
        self.raw_roll = math.degrees(math.atan2(ay, az if az else 1e-6))
        # Offsets go on the accelerometer term, not the output: the filter
        # blends this with its own integrated estimate, so both have to be
        # in the same frame or the result drifts back to the uncorrected one.
        accel_pitch = self.raw_pitch - self.pitch_offset
        accel_roll = _wrap180(self.raw_roll - self.roll_offset)
        alpha = self.p.filter_alpha
        self.pitch = alpha * (self.pitch + gyro[1] * dt) + (1 - alpha) * accel_pitch
        self.roll = alpha * (self.roll + gyro[0] * dt) + (1 - alpha) * accel_roll
        self.gyro = gyro

        msg = Imu()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.p.frame_id
        r, p = math.radians(self.roll) / 2.0, math.radians(self.pitch) / 2.0
        msg.orientation.w = math.cos(r) * math.cos(p)
        msg.orientation.x = math.sin(r) * math.cos(p)
        msg.orientation.y = math.cos(r) * math.sin(p)
        msg.orientation.z = -math.sin(r) * math.sin(p)
        msg.orientation_covariance = [0.0003, 0.0, 0.0, 0.0, 0.0003, 0.0, 0.0, 0.0, 1e6]
        msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z = (
            float(math.radians(v)) for v in gyro)
        msg.angular_velocity_covariance = [4e-6, 0.0, 0.0, 0.0, 4e-6, 0.0, 0.0, 0.0, 4e-6]
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = (
            float(v * G) for v in accel)
        msg.linear_acceleration_covariance = [0.004, 0.0, 0.0, 0.0, 0.004, 0.0, 0.0, 0.0, 0.004]
        self.pub.publish(msg)

    def _publish_status(self) -> None:
        status = {
            "available": self.sensor.available,
            "pitch": round(self.pitch, 1),
            "roll": round(self.roll, 1),
            "raw_pitch": round(self.raw_pitch, 2),
            "raw_roll": round(self.raw_roll, 2),
            "gyro_z_dps": round(float(self.gyro[2]), 3),
            "temperature": round(self.temperature, 1),
            "offsets": {"pitch": self.pitch_offset, "roll": self.roll_offset},
            "read_errors": self.read_errors,
            "error": self.sensor.error,
        }
        self.status.publish(status, OK if self.sensor.available else ERROR,
                            self.sensor.error or "ok")


def main(args=None) -> None:
    run(ImuNode, args)


if __name__ == "__main__":
    main()
