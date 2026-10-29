"""
PCA9685 16-channel PWM driver, written directly against SMBus.

Deliberately has no Adafruit Blinka dependency. Blinka pulls in
RPi.GPIO-era plumbing that is the main thing that breaks when you move an
old Raspberry Pi project onto Trixie and Python 3.13. The chip itself is
simple enough that owning the driver is cheaper than owning the
dependency.
"""

from __future__ import annotations

import math
import threading
import time

from . import i2c
from .. import config

MODE1 = 0x00
MODE2 = 0x01
PRESCALE = 0xFE
LED0_ON_L = 0x06
ALL_LED_ON_L = 0xFA

MODE1_RESTART = 0x80
MODE1_SLEEP = 0x10
MODE1_AI = 0x20
MODE1_ALLCALL = 0x01
MODE2_OUTDRV = 0x04

_OSC_HZ = 25_000_000.0


class PCA9685:
    def __init__(self, address: int = config.PCA9685_ADDRESS, frequency: int = config.PWM_FREQUENCY):
        self.address = address
        self._lock = threading.RLock()
        self._frequency = 0
        self._duty = [0] * 16
        self.reset()
        self.set_frequency(frequency)

    # -- low level ---------------------------------------------------------
    def reset(self) -> None:
        with self._lock:
            i2c.write_byte_data(self.address, MODE2, MODE2_OUTDRV)
            # Disable all-call (bit 0) and sub-address (bits 1-3). When
            # all-call is on the PCA9685 responds at 0x70 *and* -- on the
            # BCM2835 I2C controller -- ghosts every other address on the
            # bus, making i2cdetect light up the entire grid.
            i2c.write_byte_data(self.address, MODE1, 0x00)
            time.sleep(0.005)
            mode1 = i2c.read_byte_data(self.address, MODE1) & ~MODE1_SLEEP
            i2c.write_byte_data(self.address, MODE1, mode1 | MODE1_AI)
            time.sleep(0.005)

    def set_frequency(self, frequency: int) -> None:
        frequency = max(24, min(1526, int(frequency)))
        prescale = int(math.floor(_OSC_HZ / (4096.0 * frequency) + 0.5)) - 1
        prescale = max(3, min(255, prescale))
        with self._lock:
            old = i2c.read_byte_data(self.address, MODE1)
            i2c.write_byte_data(self.address, MODE1, (old & 0x7F) | MODE1_SLEEP)
            i2c.write_byte_data(self.address, PRESCALE, prescale)
            i2c.write_byte_data(self.address, MODE1, old)
            time.sleep(0.005)
            i2c.write_byte_data(self.address, MODE1, old | MODE1_RESTART | MODE1_AI)
            self._frequency = frequency

    @property
    def frequency(self) -> int:
        return self._frequency

    def set_pwm(self, channel: int, on: int, off: int) -> None:
        """Raw 12-bit on/off tick positions."""
        if not 0 <= channel <= 15:
            raise ValueError(f"channel {channel} out of range")
        on &= 0x1FFF
        off &= 0x1FFF
        with self._lock:
            i2c.write_block(
                self.address,
                LED0_ON_L + 4 * channel,
                [on & 0xFF, on >> 8, off & 0xFF, off >> 8],
            )

    def set_duty(self, channel: int, duty: int) -> None:
        """Duty cycle 0..4095. Uses the chip's full-on/full-off bits at the ends."""
        duty = max(0, min(4095, int(duty)))
        self._duty[channel] = duty
        if duty <= 0:
            self.set_pwm(channel, 0, 0x1000)      # full off
        elif duty >= 4095:
            self.set_pwm(channel, 0x1000, 0)      # full on
        else:
            self.set_pwm(channel, 0, duty)

    def get_duty(self, channel: int) -> int:
        return self._duty[channel]

    def set_fraction(self, channel: int, fraction: float) -> None:
        self.set_duty(channel, int(round(max(0.0, min(1.0, fraction)) * 4095)))

    # -- servo helpers -----------------------------------------------------
    def set_pulse_us(self, channel: int, microseconds: float) -> None:
        period_us = 1_000_000.0 / self._frequency
        self.set_duty(channel, int(round(microseconds / period_us * 4096.0)))

    def set_angle(self, channel: int, angle: float) -> None:
        angle = max(0.0, min(float(config.SERVO_RANGE_DEG), float(angle)))
        span = config.SERVO_MAX_PULSE_US - config.SERVO_MIN_PULSE_US
        self.set_pulse_us(channel, config.SERVO_MIN_PULSE_US + span * angle / config.SERVO_RANGE_DEG)

    def release(self, channel: int) -> None:
        """Stop driving a channel entirely (servo goes limp, motor coasts)."""
        self._duty[channel] = 0
        self.set_pwm(channel, 0, 0x1000)

    def all_off(self) -> None:
        with self._lock:
            i2c.write_block(self.address, ALL_LED_ON_L, [0, 0, 0, 0x10])
            self._duty = [0] * 16


_device: PCA9685 | None = None
_device_lock = threading.Lock()


def device() -> PCA9685:
    """The one PCA9685 instance the whole program shares."""
    global _device
    if _device is None:
        with _device_lock:
            if _device is None:
                _device = PCA9685()
    return _device
