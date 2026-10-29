"""
WS2812 chain on GPIO10, driven by shaping SPI MOSI bytes into the WS2812
bit timing: each data bit becomes one SPI byte at 6.4 MHz, 0x80 for a 0 and
0xF8 for a 1.

Replaces rpi_ws281x, which needs root and pokes /dev/mem. SPI needs no
privileges beyond the device group (dialout on Ubuntu, spi on Raspberry Pi
OS). The kernel SPI driver owns GPIO10 and GPIO11 while loaded;
`dtoverlay=spi0-1cs,no_miso` keeps GPIO7 (CE1, the left encoder's channel
B) and GPIO9 (MISO) free.
"""

from __future__ import annotations

import numpy as np

try:
    import spidev
    IMPORT_ERROR = ""
except ImportError:  # pragma: no cover
    spidev = None
    IMPORT_ERROR = "python3-spidev not installed"

ORDER_OFFSETS = {
    "RGB": (0, 1, 2), "RBG": (0, 2, 1), "GRB": (1, 0, 2),
    "GBR": (2, 0, 1), "BRG": (1, 2, 0), "BGR": (2, 1, 0),
}
SPI_HZ = 6_400_000


def encode(pixels: np.ndarray, brightness: int, order: str = "GRB") -> list[int]:
    """(N, 3) RGB uint8 pixels -> SPI bytes, 8 per colour bit."""
    red_i, green_i, blue_i = ORDER_OFFSETS.get(order, (1, 0, 2))
    scaled = (pixels.astype(np.uint16) * int(brightness) // 255).astype(np.uint8)
    ordered = np.zeros_like(scaled)
    ordered[:, red_i] = scaled[:, 0]
    ordered[:, green_i] = scaled[:, 1]
    ordered[:, blue_i] = scaled[:, 2]
    flat = ordered.ravel()
    out = np.zeros(flat.size * 8, dtype=np.uint8)
    for bit in range(8):
        out[7 - bit::8] = ((flat >> bit) & 1) * 0x78 + 0x80
    return out.tolist()


class Strip:
    def __init__(self, count: int, bus: int = 0, device: int = 0,
                 order: str = "GRB") -> None:
        self.count = int(count)
        self.order = order
        self.available = False
        self.error = ""
        self._spi = None
        if spidev is None:
            self.error = IMPORT_ERROR
            return
        try:
            self._spi = spidev.SpiDev()
            self._spi.open(bus, device)
            self._spi.mode = 0
            self._spi.max_speed_hz = SPI_HZ
            self.available = True
        except Exception as exc:
            self.error = (f"cannot open /dev/spidev{bus}.{device}: {exc}. Enable SPI "
                          "(dtparam=spi=on in /boot/firmware/config.txt), check the "
                          "device group, and reboot.")

    def show(self, pixels: np.ndarray, brightness: int) -> None:
        if not self.available:
            return
        try:
            self._spi.xfer(encode(pixels, brightness, self.order), SPI_HZ)
        except OSError:
            pass

    def close(self) -> None:
        if self._spi is not None:
            try:
                self._spi.close()
            except Exception:
                pass
