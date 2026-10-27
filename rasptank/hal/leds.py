"""
WS2812 chain on GPIO10, driven by shaping SPI MOSI bytes into the
WS2812 bit timing.

This replaces rpi_ws281x, which needs root, pokes /dev/mem, and is a
recurring source of breakage on current kernels. SPI needs no privileges
beyond membership of the `spi` group.

Cost of this approach: the kernel SPI driver owns GPIO 9, 10 and 11 while
it is loaded, so LED port 3 on the HAT (GPIO11 = SPI0 SCLK) cannot be
used at the same time. install.sh adds `no_miso` to the overlay so that
GPIO9 stays available for LED port 1.
"""

from __future__ import annotations

import threading
import time

import numpy as np

from .. import config

try:
    import spidev
except ImportError:  # pragma: no cover
    spidev = None

_ORDER_OFFSETS = {
    "RGB": (0, 1, 2), "RBG": (0, 2, 1), "GRB": (1, 0, 2),
    "GBR": (2, 0, 1), "BRG": (1, 2, 0), "BGR": (2, 1, 0),
}


class LedStrip(threading.Thread):
    daemon = True

    def __init__(self) -> None:
        super().__init__(name="leds")
        self.count = config.WS2812_COUNT
        self.brightness = config.WS2812_BRIGHTNESS
        self.red_i, self.green_i, self.blue_i = _ORDER_OFFSETS.get(config.WS2812_ORDER, (1, 0, 2))
        self.pixels = np.zeros((self.count, 3), dtype=np.uint8)
        self.available = False
        self.error = ""
        self.mode = "off"
        self._colour = (0, 0, 0)
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._running = True
        self._spi = None
        self._open()

    def _open(self) -> None:
        if not config.WS2812_ENABLED:
            self.error = "disabled in config"
            return
        if spidev is None:
            self.error = "python3-spidev not installed"
            return
        try:
            self._spi = spidev.SpiDev()
            self._spi.open(config.WS2812_SPI_BUS, config.WS2812_SPI_DEVICE)
            self._spi.mode = 0
            self._spi.max_speed_hz = 6_400_000
            self.available = True
        except Exception as exc:
            self.error = (
                f"cannot open /dev/spidev{config.WS2812_SPI_BUS}.{config.WS2812_SPI_DEVICE}: {exc}. "
                "Enable SPI (dtparam=spi=on in /boot/firmware/config.txt) and reboot."
            )

    # -- pixel writes ------------------------------------------------------
    def _encode(self) -> list[int]:
        scaled = (self.pixels.astype(np.uint16) * self.brightness // 255).astype(np.uint8)
        ordered = np.zeros_like(scaled)
        ordered[:, self.red_i] = scaled[:, 0]
        ordered[:, self.green_i] = scaled[:, 1]
        ordered[:, self.blue_i] = scaled[:, 2]
        flat = ordered.ravel()
        out = np.zeros(flat.size * 8, dtype=np.uint8)
        for bit in range(8):
            out[7 - bit::8] = ((flat >> bit) & 1) * 0x78 + 0x80
        return out.tolist()

    def show(self) -> None:
        if not self.available:
            return
        try:
            self._spi.xfer(self._encode(), 6_400_000)
        except OSError:
            pass

    def set_pixel(self, index: int, r: int, g: int, b: int, show: bool = True) -> None:
        with self._lock:
            if 0 <= index < self.count:
                self.pixels[index] = (r & 0xFF, g & 0xFF, b & 0xFF)
                if show:
                    self.show()

    def set_all(self, r: int, g: int, b: int, show: bool = True) -> None:
        with self._lock:
            self.pixels[:] = (r & 0xFF, g & 0xFF, b & 0xFF)
            if show:
                self.show()

    def set_brightness(self, value: int) -> None:
        with self._lock:
            self.brightness = max(0, min(255, int(value)))
            self.show()

    # -- modes -------------------------------------------------------------
    def _set_mode(self, mode: str, colour=(0, 0, 0)) -> None:
        with self._lock:
            self.mode = mode
            self._colour = colour
        self._wake.set()

    def off(self) -> None:
        self._set_mode("off")
        self.set_all(0, 0, 0)

    def solid(self, r: int, g: int, b: int) -> None:
        self._set_mode("solid", (r, g, b))
        self.set_all(r, g, b)

    def breathe(self, r: int = 60, g: int = 90, b: int = 255) -> None:
        self._set_mode("breathe", (r, g, b))

    def police(self) -> None:
        self._set_mode("police")

    def rainbow(self) -> None:
        self._set_mode("rainbow")

    def flowing(self, r: int = 0, g: int = 120, b: int = 255) -> None:
        self._set_mode("flowing", (r, g, b))

    def status(self) -> dict:
        return {
            "available": self.available,
            "mode": self.mode,
            "brightness": self.brightness,
            "count": self.count,
            "error": self.error,
        }

    # -- animation loop ----------------------------------------------------
    @staticmethod
    def _wheel(position: int):
        position &= 255
        if position < 85:
            return (255 - position * 3, position * 3, 0)
        if position < 170:
            position -= 85
            return (0, 255 - position * 3, position * 3)
        position -= 170
        return (position * 3, 0, 255 - position * 3)

    def run(self) -> None:
        phase = 0
        while self._running:
            mode = self.mode
            if not self.available or mode in ("off", "solid"):
                self._wake.wait(0.2)
                self._wake.clear()
                continue

            if mode == "breathe":
                r, g, b = self._colour
                for step in list(range(0, 21)) + list(range(20, -1, -1)):
                    if self.mode != "breathe" or not self._running:
                        break
                    k = step / 20.0
                    self.set_all(int(r * k), int(g * k), int(b * k))
                    time.sleep(0.035)

            elif mode == "police":
                for _ in range(3):
                    if self.mode != "police":
                        break
                    self._half(0, 0, 255, 0, 0, 0)
                    time.sleep(0.12)
                    self._half(0, 0, 0, 0, 0, 255)
                    time.sleep(0.12)
                for _ in range(3):
                    if self.mode != "police":
                        break
                    self.set_all(255, 0, 0)
                    time.sleep(0.12)
                    self.set_all(0, 0, 0)
                    time.sleep(0.12)

            elif mode == "rainbow":
                with self._lock:
                    for i in range(self.count):
                        self.pixels[i] = self._wheel((i * 256 // self.count + phase) & 255)
                    self.show()
                phase = (phase + 3) & 255
                time.sleep(0.03)

            elif mode == "flowing":
                r, g, b = self._colour
                with self._lock:
                    for i in range(self.count):
                        k = 0.15 + 0.85 * (0.5 + 0.5 * np.sin((i / max(1, self.count) * 6.283) + phase / 12.0))
                        self.pixels[i] = (int(r * k), int(g * k), int(b * k))
                    self.show()
                phase += 1
                time.sleep(0.04)
            else:
                time.sleep(0.1)

    def _half(self, lr, lg, lb, rr, rg, rb) -> None:
        with self._lock:
            half = max(1, self.count // 2)
            self.pixels[:half] = (lr, lg, lb)
            self.pixels[half:] = (rr, rg, rb)
            self.show()

    def shutdown(self) -> None:
        self._running = False
        try:
            self.set_all(0, 0, 0)
            if self._spi:
                self._spi.close()
        except Exception:
            pass


_strip: LedStrip | None = None
_lock = threading.Lock()


def strip() -> LedStrip:
    global _strip
    if _strip is None:
        with _lock:
            if _strip is None:
                item = LedStrip()
                item.start()
                _strip = item
    return _strip
