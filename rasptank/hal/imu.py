"""
MPU6050 accelerometer + gyro, if the optional module is fitted.

Replaces the abandoned mpu6050-raspberrypi package (last touched years
ago, no Python 3.13 wheels). The register map is short enough to inline.

Provides a complementary-filtered pitch and roll, which is what the
camera-stabilising behaviour needs.
"""

from __future__ import annotations

import logging
import math
import threading
import time

from . import i2c
from .. import config

log = logging.getLogger(__name__)

PWR_MGMT_1 = 0x6B
SMPLRT_DIV = 0x19
CONFIG_REG = 0x1A
GYRO_CONFIG = 0x1B
ACCEL_CONFIG = 0x1C
ACCEL_XOUT_H = 0x3B
WHO_AM_I = 0x75

# The genuine part reports 0x68. The clones on most kit modules report one
# of these instead, and are otherwise register-compatible.
WHO_AM_I_VALUES = (0x68, 0x69, 0x70, 0x71, 0x72, 0x73, 0x98)

ACCEL_SCALE = 16384.0    # +/- 2g
GYRO_SCALE = 131.0       # +/- 250 deg/s


def _to_signed(value: int) -> int:
    return value - 65536 if value > 32767 else value


def _wrap180(degrees: float) -> float:
    """Fold an angle back into -180..180.

    Needed because an inverted board sits near the +/-180 discontinuity:
    subtracting a -178 offset from a +179 reading gives 357, which is
    really -3.
    """
    return (degrees + 180.0) % 360.0 - 180.0


class MPU6050(threading.Thread):
    daemon = True

    def __init__(self, address: int = config.MPU6050_ADDRESS) -> None:
        super().__init__(name="imu")
        self.address = address
        self.available = False
        self.error = ""
        self.pitch = 0.0
        self.roll = 0.0
        self.accel = (0.0, 0.0, 0.0)
        self.gyro = (0.0, 0.0, 0.0)
        self.temperature = 0.0
        self._bias = (0.0, 0.0, 0.0)
        self._running = True

        if not config.IMU_ENABLED:
            self.error = "disabled in config"
            return
        if not i2c.probe(address):
            self.error = f"no device at 0x{address:02X}"
            return
        if not i2c.register_matches(address, WHO_AM_I, WHO_AM_I_VALUES):
            # Something ACKs at 0x68 but is not an MPU6050. Refuse it rather
            # than reading garbage registers and throwing later.
            self.error = f"device at 0x{address:02X} is not an MPU6050"
            return
        try:
            i2c.write_byte_data(address, PWR_MGMT_1, 0x00)
            time.sleep(0.05)
            i2c.write_byte_data(address, SMPLRT_DIV, 0x07)
            i2c.write_byte_data(address, CONFIG_REG, 0x03)      # 44 Hz DLPF
            i2c.write_byte_data(address, GYRO_CONFIG, 0x00)
            i2c.write_byte_data(address, ACCEL_CONFIG, 0x00)
            self.available = True
            self.calibrate()
        except OSError as exc:
            self.error = str(exc)

    def read_raw(self):
        data = i2c.read_block(self.address, ACCEL_XOUT_H, 14)
        values = [_to_signed((data[i] << 8) | data[i + 1]) for i in range(0, 14, 2)]
        accel = tuple(v / ACCEL_SCALE for v in values[0:3])
        temperature = values[3] / 340.0 + 36.53
        gyro = tuple(v / GYRO_SCALE for v in values[4:7])
        return accel, gyro, temperature

    def calibrate(self, samples: int = 80) -> None:
        if not self.available:
            return
        totals = [0.0, 0.0, 0.0]
        for _ in range(samples):
            try:
                _, gyro, _ = self.read_raw()
            except OSError:
                return
            for axis in range(3):
                totals[axis] += gyro[axis]
            time.sleep(0.005)
        self._bias = tuple(total / samples for total in totals)

    def status(self) -> dict:
        return {
            "available": self.available,
            "pitch": round(self.pitch, 1),
            "roll": round(self.roll, 1),
            "temperature": round(self.temperature, 1),
            "error": self.error,
        }

    def run(self) -> None:
        if not self.available:
            return
        previous = time.monotonic()
        while self._running:
            try:
                accel, gyro, temperature = self.read_raw()
            except OSError:
                time.sleep(0.2)
                continue
            now = time.monotonic()
            dt = min(0.2, now - previous)
            previous = now

            ax, ay, az = accel
            gx = gyro[0] - self._bias[0]
            gy = gyro[1] - self._bias[1]

            # Offsets go on the accelerometer term, not the output: the
            # complementary filter blends this with its own integrated
            # estimate, so both have to be in the same frame or the result
            # drifts back toward the uncorrected angle.
            accel_pitch = (math.degrees(math.atan2(-ax, math.sqrt(ay * ay + az * az)))
                           - getattr(config, "IMU_PITCH_OFFSET_DEG", 0.0))
            accel_roll = _wrap180(math.degrees(math.atan2(ay, az if az else 1e-6))
                                  - getattr(config, "IMU_ROLL_OFFSET_DEG", 0.0))

            alpha = 0.96
            self.pitch = alpha * (self.pitch + gy * dt) + (1 - alpha) * accel_pitch
            self.roll = alpha * (self.roll + gx * dt) + (1 - alpha) * accel_roll
            self.accel = accel
            # Mounting sign applied here, once, so every reader -- odometry,
            # the yaw loop, telemetry -- sees the same convention:
            # positive Z is a leftward (counter-clockwise) yaw.
            self.gyro = (gx, gy, (gyro[2] - self._bias[2])
                         * getattr(config, "IMU_GYRO_SIGN", 1.0))
            self.temperature = temperature
            time.sleep(0.02)

    def shutdown(self) -> None:
        self._running = False


_imu: MPU6050 | None = None
_lock = threading.Lock()


def imu() -> MPU6050:
    global _imu
    with _lock:
        if _imu is None:
            device = MPU6050()
            if device.available:
                device.start()
            _imu = device
    return _imu
