"""
ADCs at 0x48: the external ADS1115 that is fitted, or the HAT's on-board
ADS7830 (lost to a wiring short on this robot, kept for completeness).

Both expose read_voltage(channel) / read_fraction(channel), so the power
node does not care which chip is fitted. Battery is on A0, the cliff sensor
on A1, and A2 is reserved for a rear cliff sensor (task T-093k).
"""

from __future__ import annotations

import logging
import threading
import time

from . import i2c

log = logging.getLogger(__name__)


class ADS7830:
    _CMD = 0x84     # single-ended, internal reference off, A/D on

    def __init__(self, address: int = 0x48, vref: float = 5.05) -> None:
        self.address = address
        self.vref = vref
        self.available = i2c.probe(address)

    def read_raw(self, channel: int) -> int | None:
        if not self.available:
            return None
        command = self._CMD | (((channel << 2 | channel >> 1) & 0x07) << 4)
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
        return None if raw is None else raw / 255.0 * self.vref

    def read_fraction(self, channel: int) -> float | None:
        raw = self.read_raw(channel)
        return None if raw is None else raw / 255.0


class ADS1115:
    """16-bit ADC, single-shot conversions at 128 SPS (~12 ms each with bus
    overhead)."""

    CONVERSION = 0x00
    CONFIG = 0x01

    # PGA full-scale ranges (volts) keyed by the 3-bit gain code.
    _FS_RANGE = {0: 6.144, 1: 4.096, 2: 2.048, 3: 1.024, 4: 0.512, 5: 0.256}

    def __init__(self, address: int = 0x48, gain: int = 1) -> None:
        self.address = address
        self.gain = gain
        self.full_scale = self._FS_RANGE.get(gain, 4.096)
        self.available = i2c.probe(address)
        # A conversion is a MUX write, a 9 ms wait, then a read. Two threads
        # interleaving there means one of them reads the other's channel --
        # the battery voltage returned as a cliff reading, which looks
        # exactly like a drop. So the sequence is atomic.
        self._lock = threading.RLock()

    def read_raw(self, channel: int) -> int | None:
        """Signed 16-bit single-ended reading on A0-A3, or None."""
        if not self.available or not 0 <= channel <= 3:
            return None
        # Config high byte: OS=1 (start), MUX=100+channel (single-ended),
        # PGA=gain, MODE=1 (single-shot). Low byte: DR=100 (128 SPS),
        # comparator disabled.
        mux = 0b100 | channel
        config_hi = 0x80 | (mux << 4) | (self.gain << 1) | 0x01
        config_lo = 0x83
        with self._lock:
            try:
                i2c.write_block(self.address, self.CONFIG, [config_hi, config_lo])
            except OSError as exc:
                log.debug("ADS1115 config write failed: %s", exc)
                return None
            time.sleep(0.009)       # 128 SPS -> ~7.8 ms per conversion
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
        return None if raw is None else raw / 32768.0 * self.full_scale

    def read_fraction(self, channel: int) -> float | None:
        raw = self.read_raw(channel)
        return None if raw is None else max(0.0, min(1.0, raw / 32768.0))


def make_adc(kind: str, address: int = 0x48, vref: float = 5.05):
    if str(kind).lower() == "ads7830":
        return ADS7830(address, vref)
    return ADS1115(address)
