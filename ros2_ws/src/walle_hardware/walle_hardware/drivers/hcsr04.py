"""
HC-SR04 ultrasonic ranger on two GPIO pins, timed with lgpio's kernel
edge timestamps.

The old firmware used gpiozero's DistanceSensor. This talks to lgpio
directly instead: the echo width comes from the kernel's nanosecond edge
stamps rather than from when Python got round to looking, and one fewer
dependency is one fewer thing to break on the next OS move.

Readings:
    a number        echo received, in cm, clamped to max_m
    max_m * 100     echo longer than max_m, i.e. no object in range. A dead
                    or unplugged sensor ALSO reads like this, which is why
                    the sonar node counts consecutive pinned readings.
    None            no echo pulse at all: the sensor is not responding
"""

from __future__ import annotations

import threading
import time

from . import gpio

SPEED_OF_SOUND_CM_S = 34_300.0
# A no-object pulse is 38-48 ms (the rear module: 47.8 ms, measured). The
# width itself comes from kernel timestamps, but the edge reaches Python late
# on a loaded Pi: 60 ms left the rear sonar ~12 ms of slack, so open space
# timed out as "no pulse" and the sensor kept being declared dead.
ECHO_TIMEOUT_S = 0.10


class Ultrasonic:
    def __init__(self, name: str, trigger: int, echo: int, max_m: float = 2.0) -> None:
        self.name = name
        self.trigger = int(trigger)
        self.echo = int(echo)
        self.max_cm = float(max_m) * 100.0
        self.available = False
        self.error = ""
        self._rise = None
        self._width_ns = None
        self._done = threading.Event()
        self._callback = None
        try:
            self._handle = gpio.chip()
            lgpio = gpio.lgpio
            lgpio.gpio_claim_output(self._handle, self.trigger, 0)
            lgpio.gpio_claim_alert(self._handle, self.echo, lgpio.BOTH_EDGES)
            self._callback = lgpio.callback(self._handle, self.echo,
                                            lgpio.BOTH_EDGES, self._on_edge)
            self.available = True
        except Exception as exc:
            self.error = gpio.explain(exc)
            self.close()

    def _on_edge(self, _chip, _gpio, level, tick) -> None:
        if level == 1:
            self._rise = tick
        elif level == 0 and self._rise is not None:
            self._width_ns = tick - self._rise
            self._done.set()

    def distance_cm(self) -> float | None:
        """One ping. Blocks for at most ECHO_TIMEOUT_S."""
        if not self.available:
            return None
        lgpio = gpio.lgpio
        self._rise = None
        self._width_ns = None
        self._done.clear()
        lgpio.gpio_write(self._handle, self.trigger, 1)
        time.sleep(0.00001)          # >= 10 us; Python overshoots, which is fine
        lgpio.gpio_write(self._handle, self.trigger, 0)
        if not self._done.wait(ECHO_TIMEOUT_S) or self._width_ns is None:
            # The pulse started but its end has not reached us: nothing in
            # range (or a very late edge), not a silent sensor.
            return self.max_cm if self._rise is not None else None
        distance = self._width_ns / 1e9 * SPEED_OF_SOUND_CM_S / 2.0
        return round(min(distance, self.max_cm), 1)

    def close(self) -> None:
        if self._callback is not None:
            try:
                self._callback.cancel()
            except Exception:
                pass
            self._callback = None
        gpio.free(self.trigger)
        gpio.free(self.echo)
        self.available = False
