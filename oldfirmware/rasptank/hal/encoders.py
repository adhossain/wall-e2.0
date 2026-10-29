"""
Wheel encoders and odometry.

Two quadrature encoders, one per track. Channel A carries the pulse train,
channel B is 90 degrees out of phase, so B's level at A's rising edge tells
you which way the wheel turned.

Full quadrature decode, all four transitions per cycle.

Direction comes from the levels lgpio passes into the callback, captured at
the edge itself. An earlier version counted only channel A's rising edge and
read channel B back inside the handler to get direction. That races: by the
time the handler runs, B has often already moved, so each count picks a
direction at random and the totals cancel instead of accumulating. Reading a
pin to learn what it was doing a moment ago does not work.

The cost is about 9,300 callbacks a second at full speed across both
encoders. That is real load, but a wrong sign is worse than a busy core, and
the invalid-transition counter below makes a channel that is genuinely
dropping edges visible rather than silent.

This talks to lgpio directly rather than through gpiozero. gpiozero's
RotaryEncoder decodes all four transitions by design and there is no way to
ask it for less.

Note BCM7 (left channel B) is CE1. It needs the spi0-1cs,no_miso overlay
in /boot/firmware/config.txt or the SPI driver holds it and the claim fails
with "GPIO busy".
"""

from __future__ import annotations

import logging
import math
import threading
import time
from collections import deque

from .. import config

log = logging.getLogger(__name__)

try:
    import lgpio
    LGPIO_ERROR = ""
except Exception as exc:  # pragma: no cover
    lgpio = None
    LGPIO_ERROR = str(exc)


def _explain(exc: Exception) -> str:
    """Turn lgpio's terse errors into something actionable."""
    text = str(exc)
    if "busy" in text.lower():
        return (f"{text} -- another process already holds this pin. "
                "Usually the firmware itself: sudo systemctl stop rasptank. "
                "For BCM7, check the spi0-1cs,no_miso overlay is present.")
    return text


class _Wheel:
    """One encoder: edge counting plus a short speed history."""

    def __init__(self, name: str, counts_per_m: float, invert: bool) -> None:
        self.name = name
        self.counts_per_m = float(counts_per_m)
        self.invert = bool(invert)
        self.counts = 0            # written only by this wheel's callbacks
        self.skipped = 0           # invalid transitions = dropped edges
        self.a_level = 0
        self.b_level = 0
        self.state = 0
        self._history: deque[tuple[float, int]] = deque(maxlen=64)

    @property
    def metres(self) -> float:
        return self.counts / self.counts_per_m

    def sample(self, now: float) -> None:
        self._history.append((now, self.counts))

    def speed(self, window: float) -> float:
        """Metres per second over the trailing window, 0.0 if not enough data."""
        if len(self._history) < 2:
            return 0.0
        now, counts_now = self._history[-1]
        cutoff = now - window
        for stamp, counts_then in reversed(self._history):
            if stamp <= cutoff:
                span = now - stamp
                if span <= 0:
                    return 0.0
                return (counts_now - counts_then) / self.counts_per_m / span
        stamp, counts_then = self._history[0]
        span = now - stamp
        if span <= 0:
            return 0.0
        return (counts_now - counts_then) / self.counts_per_m / span


class Encoders:
    """Both encoders, plus dead-reckoned pose.

    Fails soft: if lgpio is missing or a pin is held by another driver, the
    object still exists, .available is False and .blocked says why. Nothing
    else in the firmware has to care.
    """

    def __init__(self) -> None:
        self.available = False
        self.blocked: dict[str, str] = {}
        self._handle = None
        self._callbacks: list = []
        self._lock = threading.RLock()
        self._thread: threading.Thread | None = None
        self._running = False

        # pose, metres and radians, in the frame the robot started in
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self._last_counts = (0, 0)

        self.left = _Wheel("left",
                           config.ENCODER_COUNTS_PER_M_LEFT,
                           config.ENCODER_LEFT_INVERT)
        self.right = _Wheel("right",
                            config.ENCODER_COUNTS_PER_M_RIGHT,
                            config.ENCODER_RIGHT_INVERT)

        if not config.ENCODER_ENABLED:
            self.blocked["encoders"] = "disabled in config"
            return
        if lgpio is None:
            self.blocked["encoders"] = LGPIO_ERROR
            return

        try:
            self._handle = lgpio.gpiochip_open(0)
        except Exception as exc:
            self.blocked["encoders"] = _explain(exc)
            return

        pairs = (
            (self.left, config.ENCODER_LEFT_A, config.ENCODER_LEFT_B),
            (self.right, config.ENCODER_RIGHT_A, config.ENCODER_RIGHT_B),
        )
        claimed: list[int] = []
        for wheel, pin_a, pin_b in pairs:
            try:
                for pin, is_a in ((pin_a, True), (pin_b, False)):
                    lgpio.gpio_claim_alert(self._handle, pin, lgpio.BOTH_EDGES)
                    claimed.append(pin)
                    self._callbacks.append(
                        lgpio.callback(self._handle, pin, lgpio.BOTH_EDGES,
                                       self._make_handler(wheel, is_a))
                    )
                wheel.a_level = lgpio.gpio_read(self._handle, pin_a)
                wheel.b_level = lgpio.gpio_read(self._handle, pin_b)
                wheel.state = (wheel.a_level << 1) | wheel.b_level
            except Exception as exc:
                self.blocked[wheel.name] = _explain(exc)
                log.warning("encoder %s unavailable: %s", wheel.name, self.blocked[wheel.name])

        if self.blocked:
            self._release(claimed)
            return

        self._claimed = claimed
        self.available = True
        self._start_thread()

    # -- counting ----------------------------------------------------------
    # Gray-code transition table. States are (A << 1) | B, which cycles
    # 0 -> 1 -> 3 -> 2 -> 0 one way and the reverse the other. Anything else
    # means an edge went missing, so it is counted but not acted on.
    _FORWARD = {(0, 1), (1, 3), (3, 2), (2, 0)}
    _REVERSE = {(0, 2), (2, 3), (3, 1), (1, 0)}

    def _make_handler(self, wheel: _Wheel, is_channel_a: bool):
        """One closure per channel. Runs on every edge, so it stays short."""

        def handler(chip, gpio, level, tick):
            if level > 1:          # lgpio watchdog tick, not a real edge
                return
            if is_channel_a:
                wheel.a_level = level
            else:
                wheel.b_level = level
            state = (wheel.a_level << 1) | wheel.b_level
            previous = wheel.state
            wheel.state = state
            if state == previous:
                return
            pair = (previous, state)
            if pair in self._FORWARD:
                wheel.counts += -1 if wheel.invert else 1
            elif pair in self._REVERSE:
                wheel.counts += 1 if wheel.invert else -1
            else:
                wheel.skipped += 1

        return handler

    # -- odometry ----------------------------------------------------------
    def _start_thread(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="encoders", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        """Integrate pose off the hot path, at a fixed rate."""
        period = 1.0 / max(1.0, config.ENCODER_UPDATE_HZ)
        while self._running:
            time.sleep(period)
            now = time.monotonic()
            with self._lock:
                left_counts = self.left.counts
                right_counts = self.right.counts
                self.left.sample(now)
                self.right.sample(now)

                d_left = (left_counts - self._last_counts[0]) / self.left.counts_per_m
                d_right = (right_counts - self._last_counts[1]) / self.right.counts_per_m
                self._last_counts = (left_counts, right_counts)

                if d_left or d_right:
                    centre = (d_left + d_right) / 2.0
                    d_theta = (d_right - d_left) / config.ENCODER_TRACK_WIDTH_M
                    mid = self.theta + d_theta / 2.0
                    self.x += centre * math.cos(mid)
                    self.y += centre * math.sin(mid)
                    self.theta = (self.theta + d_theta + math.pi) % (2 * math.pi) - math.pi

    # -- public ------------------------------------------------------------
    def reset(self) -> None:
        """Zero the pose and the counters. Does not touch the hardware."""
        with self._lock:
            self.left.counts = 0
            self.right.counts = 0
            self.left.skipped = 0
            self.right.skipped = 0
            self._last_counts = (0, 0)
            self.left._history.clear()
            self.right._history.clear()
            self.x = self.y = self.theta = 0.0

    def pose(self) -> tuple[float, float, float]:
        """(x metres, y metres, heading radians) since the last reset."""
        with self._lock:
            return (self.x, self.y, self.theta)

    def speeds(self) -> tuple[float, float]:
        """(left, right) in metres per second."""
        window = config.ENCODER_SPEED_WINDOW_S
        with self._lock:
            return (self.left.speed(window), self.right.speed(window))

    def distance(self) -> tuple[float, float]:
        """(left, right) metres travelled since the last reset. Signed."""
        with self._lock:
            return (self.left.metres, self.right.metres)

    def snapshot(self) -> dict:
        """Everything the UI and telemetry need, in one lock acquisition."""
        window = config.ENCODER_SPEED_WINDOW_S
        with self._lock:
            left_speed = self.left.speed(window)
            right_speed = self.right.speed(window)
            return {
                "available": self.available,
                "blocked": dict(self.blocked),
                "counts": {"left": self.left.counts, "right": self.right.counts},
                "skipped": {"left": self.left.skipped, "right": self.right.skipped},
                "distance_m": {"left": round(self.left.metres, 4),
                               "right": round(self.right.metres, 4)},
                "speed_ms": {"left": round(left_speed, 3),
                             "right": round(right_speed, 3),
                             "centre": round((left_speed + right_speed) / 2.0, 3)},
                "pose": {"x": round(self.x, 4),
                         "y": round(self.y, 4),
                         "heading_deg": round(math.degrees(self.theta), 1)},
            }

    # -- teardown ----------------------------------------------------------
    def _release(self, pins: list[int]) -> None:
        for cb in self._callbacks:
            try:
                cb.cancel()
            except Exception:
                pass
        self._callbacks.clear()
        for pin in pins:
            try:
                lgpio.gpio_free(self._handle, pin)
            except Exception:
                pass
        try:
            lgpio.gpiochip_close(self._handle)
        except Exception:
            pass
        self._handle = None

    def shutdown(self) -> None:
        self._running = False
        thread, self._thread = self._thread, None
        if thread:
            thread.join(timeout=1.0)
        if self._handle is not None:
            self._release(getattr(self, "_claimed", []))
        self.available = False


# ---------------------------------------------------------------------------
# Module-level singleton, matching the rest of the HAL
# ---------------------------------------------------------------------------
_device: Encoders | None = None
_device_lock = threading.Lock()


def device() -> Encoders:
    global _device
    with _device_lock:
        if _device is None:
            _device = Encoders()
        return _device


def shutdown() -> None:
    global _device
    with _device_lock:
        if _device is not None:
            _device.shutdown()
            _device = None
