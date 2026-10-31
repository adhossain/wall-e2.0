"""
WS2812 chain (2 on the HAT + whatever is chained on) over SPI MOSI.

Commands on /leds/command (std_msgs/String), the same words the old
firmware's dispatcher used:
    off | solid R G B | breathe [R G B] | police | rainbow | flowing [R G B]
    brightness 0-255 | flash R G B SECONDS   (then back to the previous mode)
"""

from __future__ import annotations

import threading
import time

import numpy as np
from std_msgs.msg import String
from rclpy.node import Node

from .drivers.ws2812 import Strip
from .node_util import OK, WARN, StatusPublisher, declare, run, watch_power_mode

DEFAULTS = {
    "count": 16,
    "brightness": 130,
    "order": "GRB",
    "spi_bus": 0,
    "spi_device": 0,
    "startup_mode": "breathe 40 70 200",
    "status_hz": 1.0,
}


def _wheel(position: int):
    position &= 255
    if position < 85:
        return (255 - position * 3, position * 3, 0)
    if position < 170:
        position -= 85
        return (0, 255 - position * 3, position * 3)
    position -= 170
    return (position * 3, 0, 255 - position * 3)


class LedsNode(Node):
    def __init__(self) -> None:
        super().__init__("leds")
        self.p = declare(self, DEFAULTS)
        self.strip = Strip(self.p.count, self.p.spi_bus, self.p.spi_device, self.p.order)
        if not self.strip.available:
            self.get_logger().warning(f"LEDs unavailable: {self.strip.error}")
        self.count = self.p.count
        self.brightness = int(self.p.brightness)
        self.pixels = np.zeros((self.count, 3), dtype=np.uint8)
        self.mode = "off"
        self.colour = (0, 0, 0)
        self._restore = None
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._running = True
        self.status = StatusPublisher(self, "WS2812 chain")
        self.create_subscription(String, "/leds/command", self._on_command, 10)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)
        threading.Thread(target=self._animate, name="leds", daemon=True).start()
        self.last_command = self.p.startup_mode
        self.apply(self.p.startup_mode)
        self.sleeping = False
        watch_power_mode(self, self._on_power)

    def _on_power(self, sleeping: bool) -> None:
        self.sleeping = sleeping
        if sleeping:
            remembered = self.last_command
            self.apply("off")
            self.last_command = remembered
        else:
            self.apply(self.last_command)

    # -- pixels --------------------------------------------------------------
    def _show(self) -> None:
        self.strip.show(self.pixels, self.brightness)

    def _fill(self, r: int, g: int, b: int) -> None:
        with self._lock:
            self.pixels[:] = (r & 0xFF, g & 0xFF, b & 0xFF)
            self._show()

    def _halves(self, left, right) -> None:
        with self._lock:
            half = max(1, self.count // 2)
            self.pixels[:half] = left
            self.pixels[half:] = right
            self._show()

    # -- commands ------------------------------------------------------------
    def _set_mode(self, mode: str, colour=(0, 0, 0)) -> None:
        with self._lock:
            self.mode = mode
            self.colour = tuple(int(c) for c in colour)
        self._wake.set()

    def apply(self, text: str) -> str:
        parts = text.split()
        if not parts:
            return "empty command"
        word, args = parts[0], parts[1:]
        if word not in ("brightness", "flash"):
            self.last_command = text          # what to come back to after sleep
        if getattr(self, "sleeping", False) and word != "off":
            return ""                         # asleep: remember it, light nothing
        try:
            numbers = [int(float(a)) for a in args]
        except ValueError:
            return f"bad arguments: {text}"
        if word == "off":
            self._set_mode("off")
            self._fill(0, 0, 0)
        elif word == "solid" and len(numbers) == 3:
            self._set_mode("solid", numbers)
            self._fill(*numbers)
        elif word in ("breathe", "flowing"):
            default = (40, 70, 200) if word == "breathe" else (0, 120, 255)
            self._set_mode(word, numbers[:3] if len(numbers) >= 3 else default)
        elif word in ("police", "rainbow"):
            self._set_mode(word)
        elif word == "brightness" and numbers:
            with self._lock:
                self.brightness = max(0, min(255, numbers[0]))
                self._show()
        elif word == "flash" and len(numbers) >= 3:
            seconds = float(args[3]) if len(args) > 3 else 0.4
            with self._lock:
                self._restore = (self.mode, self.colour, time.monotonic() + seconds)
            self._set_mode("solid", numbers[:3])
            self._fill(*numbers[:3])
        else:
            return f"unknown LED command: {text}"
        return ""

    def _on_command(self, msg: String) -> None:
        error = self.apply(msg.data)
        if error:
            self.get_logger().warning(error)

    # -- animation -----------------------------------------------------------
    def _animate(self) -> None:
        phase = 0
        while self._running:
            restore = self._restore
            if restore and time.monotonic() >= restore[2]:
                self._restore = None
                mode, colour, _ = restore
                self._set_mode(mode, colour)
                if mode == "solid":
                    self._fill(*colour)
                elif mode == "off":
                    self._fill(0, 0, 0)
            mode = self.mode
            if not self.strip.available or mode in ("off", "solid"):
                self._wake.wait(0.1)
                self._wake.clear()
                continue
            if mode == "breathe":
                r, g, b = self.colour
                for step in list(range(0, 21)) + list(range(20, -1, -1)):
                    if self.mode != "breathe" or not self._running:
                        break
                    k = step / 20.0
                    self._fill(int(r * k), int(g * k), int(b * k))
                    time.sleep(0.035)
            elif mode == "police":
                for _ in range(3):
                    if self.mode != "police":
                        break
                    self._halves((0, 0, 255), (0, 0, 0))
                    time.sleep(0.12)
                    self._halves((0, 0, 0), (0, 0, 255))
                    time.sleep(0.12)
                for _ in range(3):
                    if self.mode != "police":
                        break
                    self._fill(255, 0, 0)
                    time.sleep(0.12)
                    self._fill(0, 0, 0)
                    time.sleep(0.12)
            elif mode == "rainbow":
                with self._lock:
                    for i in range(self.count):
                        self.pixels[i] = _wheel((i * 256 // self.count + phase) & 255)
                    self._show()
                phase = (phase + 3) & 255
                time.sleep(0.03)
            elif mode == "flowing":
                r, g, b = self.colour
                with self._lock:
                    for i in range(self.count):
                        k = 0.15 + 0.85 * (0.5 + 0.5 * np.sin(i / max(1, self.count) * 6.283
                                                              + phase / 12.0))
                        self.pixels[i] = (int(r * k), int(g * k), int(b * k))
                    self._show()
                phase += 1
                time.sleep(0.04)
            else:
                time.sleep(0.1)

    def _publish_status(self) -> None:
        status = {"available": self.strip.available, "mode": self.mode,
                  "brightness": self.brightness, "count": self.count,
                  "error": self.strip.error}
        self.status.publish(status, OK if self.strip.available else WARN,
                            self.strip.error or self.mode)

    def shutdown(self) -> None:
        self._running = False
        self._wake.set()
        try:
            self.pixels[:] = 0
            self._show()
        except Exception:
            pass
        self.strip.close()


def main(args=None) -> None:
    run(LedsNode, args)


if __name__ == "__main__":
    main()
