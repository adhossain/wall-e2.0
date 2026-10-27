"""
One I2C bus handle shared by every device, protected by a lock.

The original firmware opened a fresh bus (and a fresh PCA9685 object) in
every module and every thread. On a busy robot that produces interleaved
transactions and the classic "servo twitches when the battery is read"
bug. Everything here goes through one lock.

Works with either python3-smbus2 or python3-smbus; both expose the same
methods we need.
"""

from __future__ import annotations

import threading

try:
    from smbus2 import SMBus
except ImportError:  # pragma: no cover - fallback for python3-smbus
    from smbus import SMBus  # type: ignore

from .. import config

_lock = threading.RLock()
_bus: SMBus | None = None


def bus() -> SMBus:
    global _bus
    if _bus is None:
        with _lock:
            if _bus is None:
                _bus = SMBus(config.I2C_BUS)
    return _bus


def write_byte(address: int, value: int) -> None:
    with _lock:
        bus().write_byte(address, value & 0xFF)


def write_byte_data(address: int, register: int, value: int) -> None:
    with _lock:
        bus().write_byte_data(address, register, value & 0xFF)


def write_block(address: int, register: int, values) -> None:
    with _lock:
        bus().write_i2c_block_data(address, register, list(values))


def read_byte(address: int) -> int:
    with _lock:
        return bus().read_byte(address)


def read_byte_data(address: int, register: int) -> int:
    with _lock:
        return bus().read_byte_data(address, register)


def read_block(address: int, register: int, length: int):
    with _lock:
        return bus().read_i2c_block_data(address, register, length)


def probe(address: int) -> bool:
    """
    True if a device acknowledges a read at this address.

    Do NOT use write_quick() here. The Broadcom I2C controller on the Pi
    cannot issue zero-length transfers, so write_quick() reports success
    for every address on the bus and makes all 117 of them look occupied.
    A one-byte read is the only probe that produces a real NACK.

    Write-only devices (the SSD1306 is the one that matters) NACK reads
    and will look absent. Those are detected by attempting their init
    sequence instead of by probing.
    """
    try:
        with _lock:
            bus().read_byte(address)
        return True
    except OSError:
        return False


def register_matches(address: int, register: int, expected) -> bool:
    """Read one register and compare it -- an identity check, not just an ACK."""
    try:
        value = read_byte_data(address, register)
    except OSError:
        return False
    return value in expected if isinstance(expected, (set, tuple, list)) else value == expected


def scan() -> list[int]:
    return [addr for addr in range(0x03, 0x78) if probe(addr)]
