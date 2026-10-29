"""
One lgpio chip handle per process.

On Ubuntu and on Raspberry Pi OS Trixie the Pi's header goes through the
kernel's /dev/gpiochip* interface. A pin already claimed by another kernel
driver (SPI, I2C) cannot be claimed here, and you get "GPIO busy" rather
than silent corruption. Every user of this module fails soft and says why.

Note BCM7 (left encoder channel B) is SPI0 CE1. It needs
`dtoverlay=spi0-1cs,no_miso` in /boot/firmware/config.txt or the SPI driver
holds it and the claim fails with "GPIO busy".
"""

from __future__ import annotations

import threading

try:
    import lgpio
    IMPORT_ERROR = ""
except Exception as exc:  # pragma: no cover
    lgpio = None
    IMPORT_ERROR = f"python3-lgpio not available ({exc})"

_lock = threading.Lock()
_handle = None
_chip_error = ""


def explain(exc: Exception) -> str:
    """Turn lgpio's terse errors into something actionable."""
    text = str(exc)
    lowered = text.lower()
    if "busy" in lowered:
        return (f"{text} -- another process or kernel driver holds this pin. "
                "Usually a second copy of the node; for BCM7 check the "
                "spi0-1cs,no_miso overlay in /boot/firmware/config.txt")
    if "permission" in lowered or "can not open gpiochip" in lowered:
        return (f"{text} -- add the user to the dialout group (Ubuntu) or the "
                "gpio group (Raspberry Pi OS), then log in again")
    return text


def chip():
    """Shared gpiochip handle, or raise OSError with the reason."""
    global _handle, _chip_error
    if lgpio is None:
        raise OSError(IMPORT_ERROR)
    with _lock:
        if _handle is not None:
            return _handle
        # The Pi 4 header is gpiochip0; the Pi 5 moved it to gpiochip4.
        for number in (0, 4):
            try:
                _handle = lgpio.gpiochip_open(number)
                return _handle
            except Exception as exc:
                _chip_error = explain(exc)
        raise OSError(_chip_error or "no usable gpiochip")


def free(pin: int) -> None:
    if lgpio is None or _handle is None:
        return
    try:
        lgpio.gpio_free(_handle, pin)
    except Exception:
        pass
