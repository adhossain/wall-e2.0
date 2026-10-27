"""
ADS7830 8-bit ADC: battery voltage on A0, light-tracking LDRs on A1/A2.

Battery sits behind a 3k/1k divider, so the pack voltage is four times
the pin voltage. A median filter smooths out the noise a motor stall
injects into the 5V rail; without it the low-battery alarm cries wolf
every time the tracks bite.
"""

from __future__ import annotations

import logging
import statistics
import threading
import time
from collections import deque

from . import i2c
from .. import config

log = logging.getLogger(__name__)

_CMD = 0x84     # single-ended, internal reference off, A/D on


class ADS7830:
    def __init__(self, address: int = config.ADS7830_ADDRESS) -> None:
        self.address = address
        self.available = i2c.probe(address)

    def read_raw(self, channel: int) -> int | None:
        if not self.available:
            return None
        command = _CMD | (((channel << 2 | channel >> 1) & 0x07) << 4)
        try:
            return i2c.read_byte_data(self.address, command)
        except OSError:
            try:
                i2c.write_byte(self.address, command)
                return i2c.read_byte(self.address)
            except OSError as exc:
                log.debug("ADC read failed: %s", exc)
                return None

    def read_voltage(self, channel: int) -> float | None:
        raw = self.read_raw(channel)
        if raw is None:
            return None
        return raw / 255.0 * config.ADC_VREF

    def read_fraction(self, channel: int) -> float | None:
        raw = self.read_raw(channel)
        return None if raw is None else raw / 255.0


class ADS1115:
    """16-bit ADC. Drop-in replacement if the on-board ADS7830 dies.

    Wire an ADS1115 breakout to the I2C bus (SDA/SCL/GND/3V3), tie ADDR to
    GND for address 0x48, and feed the battery-divider signal into A0.
    Same address as the ADS7830 but a completely different protocol, so
    set ADC_TYPE = "ads1115" in config.py to select this driver.

    Exposes the same read_voltage()/read_fraction() interface as ADS7830
    so BatteryMonitor does not care which chip is fitted.
    """

    CONVERSION = 0x00
    CONFIG = 0x01

    # PGA full-scale ranges (volts) keyed by the 3-bit gain code.
    _FS_RANGE = {0: 6.144, 1: 4.096, 2: 2.048, 3: 1.024, 4: 0.512, 5: 0.256}

    def __init__(self, address: int = config.ADS7830_ADDRESS, gain: int = 1) -> None:
        self.address = address
        self.gain = gain
        self.full_scale = self._FS_RANGE.get(gain, 4.096)
        self.available = i2c.probe(address)
        # A conversion is a MUX write, a 9 ms wait, then a read. Two threads
        # interleaving there means one of them reads the other's channel --
        # the battery voltage returned as a cliff reading, which looks
        # exactly like a drop. The battery monitor and the cliff sensor both
        # use this chip, so the sequence has to be atomic.
        self._lock = threading.RLock()

    def read_raw(self, channel: int) -> int | None:
        """Signed 16-bit single-ended reading on A0-A3, or None."""
        if not self.available or not 0 <= channel <= 3:
            return None
        # Config high byte: OS=1 (start), MUX=100+channel (single-ended),
        # PGA=gain, MODE=1 (single-shot).
        mux = 0b100 | channel
        config_hi = 0x80 | (mux << 4) | (self.gain << 1) | 0x01
        # Config low byte: DR=100 (128 SPS), comparator disabled (0x03).
        config_lo = 0x83
        with self._lock:
            try:
                i2c.write_block(self.address, self.CONFIG, [config_hi, config_lo])
            except OSError as exc:
                log.debug("ADS1115 config write failed: %s", exc)
                return None
            # 128 SPS -> ~7.8 ms per conversion; wait a touch longer.
            time.sleep(0.009)
            try:
                data = i2c.read_block(self.address, self.CONVERSION, 2)
            except OSError as exc:
                log.debug("ADS1115 read failed: %s", exc)
                return None
        value = (data[0] << 8) | data[1]
        if value > 0x7FFF:
            value -= 0x10000
        return value

    def read_voltage(self, channel: int) -> float | None:
        raw = self.read_raw(channel)
        if raw is None:
            return None
        return raw / 32768.0 * self.full_scale

    def read_fraction(self, channel: int) -> float | None:
        raw = self.read_raw(channel)
        if raw is None:
            return None
        return max(0.0, min(1.0, raw / 32768.0))


def _make_adc():
    """Pick the ADC driver named in config; default to ADS7830."""
    kind = getattr(config, "ADC_TYPE", "ads7830").lower()
    if kind == "ads1115":
        return ADS1115(config.ADS7830_ADDRESS)
    return ADS7830(config.ADS7830_ADDRESS)


class BatteryMonitor(threading.Thread):
    daemon = True

    def __init__(self, on_low=None) -> None:
        super().__init__(name="battery")
        self.adc = _make_adc()
        self.samples: deque[float] = deque(maxlen=9)
        self.voltage = 0.0
        self.percent = 0
        self.low = False
        self.charging = False
        self.on_low = on_low
        self._running = True
        self._warned_at = 0.0
        divider = config.BATTERY_DIVIDER_R_BOTTOM / (
            config.BATTERY_DIVIDER_R_TOP + config.BATTERY_DIVIDER_R_BOTTOM
        )
        self._ratio = (1.0 / divider) * getattr(config, "BATTERY_CALIBRATION", 1.0)

    def read_once(self) -> float | None:
        pin_voltage = self.adc.read_voltage(config.ADC_BATTERY_CHANNEL)
        if pin_voltage is None:
            return None
        return pin_voltage * self._ratio     # includes BATTERY_CALIBRATION

    def light_sensors(self) -> tuple[float | None, float | None]:
        return (
            self.adc.read_fraction(config.ADC_LIGHT_LEFT_CHANNEL),
            self.adc.read_fraction(config.ADC_LIGHT_RIGHT_CHANNEL),
        )

    def status(self) -> dict:
        return {
            "available": self.adc.available,
            "voltage": round(self.voltage, 2),
            "percent": self.percent,
            "low": self.low,
        }

    def run(self) -> None:
        while self._running:
            reading = self.read_once()
            if reading is not None:
                self.samples.append(reading)
                if len(self.samples) >= 3:
                    median = statistics.median(self.samples)
                    kept = [v for v in self.samples if abs(v - median) < 0.8] or [median]
                    self.voltage = sum(kept) / len(kept)
                    span = config.BATTERY_FULL_V - config.BATTERY_EMPTY_V
                    raw_pct = (self.voltage - config.BATTERY_EMPTY_V) / span * 100.0
                    self.percent = int(max(0, min(100, round(raw_pct))))
                    self.low = self.voltage < config.BATTERY_WARN_V
                    now = time.monotonic()
                    if self.low and self.on_low and now - self._warned_at > 60:
                        self._warned_at = now
                        try:
                            self.on_low(self.voltage)
                        except Exception as exc:
                            log.debug("low battery callback failed: %s", exc)
            # Fill the filter window quickly at start-up so the UI has a
            # reading within a second rather than ten.
            time.sleep(0.3 if len(self.samples) < self.samples.maxlen else config.BATTERY_POLL_SECONDS)

    def shutdown(self) -> None:
        self._running = False


_monitor: BatteryMonitor | None = None
_lock = threading.Lock()


def battery(on_low=None) -> BatteryMonitor:
    global _monitor
    with _lock:
        if _monitor is None:
            _monitor = BatteryMonitor(on_low=on_low)
            _monitor.start()
    return _monitor
