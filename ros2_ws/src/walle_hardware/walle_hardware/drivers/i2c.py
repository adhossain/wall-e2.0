"""
One I2C bus handle per process, protected by a lock.

Carried over from the old firmware, where the original Adeept code opened a
fresh bus in every module and every thread and produced the classic "servo
twitches when the battery is read" bug. Every device in a process goes
through this one lock.

Across processes the kernel serialises each individual transfer, which is
enough for everything here except multi-transfer sequences. The only such
sequence that matters is the ADS1115 conversion (MUX write, wait, read), and
the power node is the only process that talks to that chip.

Imports smbus2 lazily, so a node on a machine without it starts, reports
"python3-smbus2 not installed" and carries on, instead of crashing at import.
"""

from __future__ import annotations

import threading

_lock = threading.RLock()
_bus = None
_bus_number = 1
IMPORT_ERROR = ""

try:
    from smbus2 import SMBus
except ImportError:  # pragma: no cover - fallback for python3-smbus
    try:
        from smbus import SMBus  # type: ignore
    except ImportError:
        SMBus = None
        IMPORT_ERROR = "python3-smbus2 not installed"


def configure(bus_number: int) -> None:
    """Pick the bus before first use. GPIO2/3 is bus 1 on every Pi 4."""
    global _bus_number
    _bus_number = int(bus_number)


def bus():
    global _bus
    if SMBus is None:
        raise OSError(IMPORT_ERROR)
    if _bus is None:
        with _lock:
            if _bus is None:
                try:
                    _bus = SMBus(_bus_number)
                except PermissionError as exc:
                    raise OSError(f"{exc} -- add the user to the dialout (Ubuntu) "
                                  "or i2c (Raspberry Pi OS) group") from exc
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

    Write-only devices (the SSD1306/SH1106 OLED) NACK reads and will look
    absent. Those are detected by attempting their init sequence instead.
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
