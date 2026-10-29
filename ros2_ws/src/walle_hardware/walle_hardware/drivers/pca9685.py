"""
PCA9685 16-channel PWM driver, written directly against SMBus.

On the Adeept Robot HAT V3 the chip is at 0x5F, NOT the usual 0x40. Servos
(channels 0-7) and the motor H-bridge (channels 8-15) share it, so they
share one PWM frequency: 50 Hz, because that is what the servos need. That
is also what limits the steering resolution to 4.88 us a step.

Under ROS more than one process drives this chip -- the base node owns the
motors and steering, the gimbal node owns pan and tilt. Each channel write
is a single I2C transfer, so the kernel keeps those from interleaving. The
part that must not happen twice is the reset: re-initialising the chip
sleeps the oscillator, which drops every channel for a few milliseconds.
So init() only resets a chip that is not already running at the right
frequency, and a second process attaching to a live chip leaves it alone.
"""

from __future__ import annotations

import math
import threading
import time

from . import i2c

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


def prescale_for(frequency: float) -> int:
    prescale = int(math.floor(_OSC_HZ / (4096.0 * frequency) + 0.5)) - 1
    return max(3, min(255, prescale))


class PCA9685:
    def __init__(self, address: int = 0x5F, frequency: int = 50) -> None:
        self.address = address
        self._lock = threading.RLock()
        self._frequency = max(24, min(1526, int(frequency)))
        self._duty = [0] * 16
        self._written = [False] * 16
        self.init()

    # -- low level ---------------------------------------------------------
    def _running_correctly(self) -> bool:
        """Awake, auto-increment on, all-call off, and at our prescale."""
        mode1 = i2c.read_byte_data(self.address, MODE1)
        prescale = i2c.read_byte_data(self.address, PRESCALE)
        awake = not (mode1 & MODE1_SLEEP)
        return (awake and (mode1 & MODE1_AI) and not (mode1 & MODE1_ALLCALL)
                and prescale == prescale_for(self._frequency))

    def init(self) -> None:
        with self._lock:
            if self._running_correctly():
                return
            self.reset()
            self.set_frequency(self._frequency)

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
        prescale = prescale_for(frequency)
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

    def set_duty(self, channel: int, duty: int, force: bool = False) -> None:
        """Duty cycle 0..4095. Uses the chip's full-on/full-off bits at the ends.

        An unchanged duty is not rewritten: the control loops call this at
        50 Hz, and at the 50 kHz bus clock this robot runs, every transfer
        costs about a millisecond. Safe because each channel has exactly one
        owning process, so nothing else changes it behind our back.
        """
        duty = max(0, min(4095, int(duty)))
        if not force and self._written[channel] and self._duty[channel] == duty:
            return
        self._duty[channel] = duty
        self._written[channel] = True
        if duty <= 0:
            self.set_pwm(channel, 0, 0x1000)      # full off
        elif duty >= 4095:
            self.set_pwm(channel, 0x1000, 0)      # full on
        else:
            self.set_pwm(channel, 0, duty)

    def get_duty(self, channel: int) -> int:
        return self._duty[channel]

    # -- servo helpers -----------------------------------------------------
    def set_pulse_us(self, channel: int, microseconds: float) -> None:
        period_us = 1_000_000.0 / self._frequency
        self.set_duty(channel, int(round(microseconds / period_us * 4096.0)))

    def set_angle(self, channel: int, angle: float, min_us: float = 500.0,
                  max_us: float = 2400.0, range_deg: float = 180.0) -> None:
        angle = max(0.0, min(float(range_deg), float(angle)))
        self.set_pulse_us(channel, min_us + (max_us - min_us) * angle / range_deg)

    def release(self, channel: int) -> None:
        """Stop driving a channel entirely (servo goes limp, motor coasts)."""
        self._duty[channel] = 0
        self._written[channel] = True
        self.set_pwm(channel, 0, 0x1000)


_devices: dict[int, PCA9685] = {}
_devices_lock = threading.Lock()


def device(address: int = 0x5F, frequency: int = 50) -> PCA9685:
    """The one PCA9685 instance per address in this process."""
    with _devices_lock:
        if address not in _devices:
            _devices[address] = PCA9685(address, frequency)
        return _devices[address]
