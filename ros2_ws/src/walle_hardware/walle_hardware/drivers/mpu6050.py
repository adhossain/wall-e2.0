"""
MPU6050 accelerometer + gyro at 0x68, raw register access only.

Replaces the abandoned mpu6050-raspberrypi package; the register map is
short enough to inline. Filtering and the mounting correction live in the
IMU node, so this stays a plain driver.
"""

from __future__ import annotations

import time

from . import i2c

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

ACCEL_SCALE = 16384.0    # +/- 2 g, LSB per g
GYRO_SCALE = 131.0       # +/- 250 deg/s, LSB per deg/s


def _to_signed(value: int) -> int:
    return value - 65536 if value > 32767 else value


class MPU6050:
    def __init__(self, address: int = 0x68) -> None:
        self.address = address
        self.available = False
        self.error = ""
        if not i2c.probe(address):
            self.error = i2c.IMPORT_ERROR or f"no device at 0x{address:02X}"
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
        except OSError as exc:
            self.error = str(exc)

    def read(self):
        """((ax, ay, az) in g, (gx, gy, gz) in deg/s, temperature C), raw
        board axes with no bias or mounting correction."""
        data = i2c.read_block(self.address, ACCEL_XOUT_H, 14)
        values = [_to_signed((data[i] << 8) | data[i + 1]) for i in range(0, 14, 2)]
        accel = tuple(v / ACCEL_SCALE for v in values[0:3])
        temperature = values[3] / 340.0 + 36.53
        gyro = tuple(v / GYRO_SCALE for v in values[4:7])
        return accel, gyro, temperature
