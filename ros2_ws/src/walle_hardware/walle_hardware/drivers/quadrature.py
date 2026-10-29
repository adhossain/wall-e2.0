"""
Quadrature wheel encoders on GPIO, full 4-transition decode.

Direction comes from the levels lgpio passes into the callback, captured at
the edge itself. An earlier version counted only channel A's rising edge and
read channel B back inside the handler to get direction. That races: by the
time the handler runs, B has often already moved, so each count picks a
direction at random and the totals cancel instead of accumulating.

The cost is about 9,300 callbacks a second at full speed across both
encoders. That is real load, but a wrong sign is worse than a busy core, and
the invalid-transition counter makes a channel that is genuinely dropping
edges visible rather than silent.

Wiring, verified by hand 2026-10-24/26 (forward counts up, 0 skipped):
    left  A = BCM4,  B = BCM7   (BCM7 is SPI0 CE1 -- needs spi0-1cs,no_miso)
    right A = BCM19, B = BCM13
"""

from __future__ import annotations

import logging

from . import gpio

log = logging.getLogger(__name__)

# Gray-code transition table. States are (A << 1) | B, which cycles
# 0 -> 1 -> 3 -> 2 -> 0 one way and the reverse the other. Anything else
# means an edge went missing, so it is counted but not acted on.
FORWARD = frozenset({(0, 1), (1, 3), (3, 2), (2, 0)})
REVERSE = frozenset({(0, 2), (2, 3), (3, 1), (1, 0)})


class Wheel:
    """One encoder's counter. Written only from its own edge callbacks."""

    def __init__(self, name: str, invert: bool = False) -> None:
        self.name = name
        self.invert = bool(invert)
        self.counts = 0
        self.skipped = 0            # invalid transitions = dropped edges
        self.a_level = 0
        self.b_level = 0
        self.state = 0

    def edge(self, is_channel_a: bool, level: int) -> None:
        """Apply one edge. Kept short: it runs thousands of times a second."""
        if is_channel_a:
            self.a_level = level
        else:
            self.b_level = level
        state = (self.a_level << 1) | self.b_level
        previous = self.state
        self.state = state
        if state == previous:
            return
        pair = (previous, state)
        if pair in FORWARD:
            self.counts += -1 if self.invert else 1
        elif pair in REVERSE:
            self.counts += 1 if self.invert else -1
        else:
            self.skipped += 1


class Encoders:
    """Both wheels. Fails soft: .available False and .blocked says why."""

    def __init__(self, left_pins: tuple[int, int], right_pins: tuple[int, int],
                 left_invert: bool = False, right_invert: bool = False) -> None:
        self.left = Wheel("left", left_invert)
        self.right = Wheel("right", right_invert)
        self.available = False
        self.blocked: dict[str, str] = {}
        self._callbacks: list = []
        self._claimed: list[int] = []

        try:
            handle = gpio.chip()
        except OSError as exc:
            self.blocked["encoders"] = str(exc)
            return
        lgpio = gpio.lgpio

        for wheel, (pin_a, pin_b) in ((self.left, left_pins), (self.right, right_pins)):
            try:
                for pin, is_a in ((pin_a, True), (pin_b, False)):
                    lgpio.gpio_claim_alert(handle, pin, lgpio.BOTH_EDGES)
                    self._claimed.append(pin)
                    self._callbacks.append(
                        lgpio.callback(handle, pin, lgpio.BOTH_EDGES,
                                       self._make_handler(wheel, is_a)))
                wheel.a_level = lgpio.gpio_read(handle, pin_a)
                wheel.b_level = lgpio.gpio_read(handle, pin_b)
                wheel.state = (wheel.a_level << 1) | wheel.b_level
            except Exception as exc:
                self.blocked[wheel.name] = gpio.explain(exc)
                log.warning("encoder %s unavailable: %s", wheel.name, self.blocked[wheel.name])

        if self.blocked:
            self.close()
            return
        self.available = True

    @staticmethod
    def _make_handler(wheel: Wheel, is_channel_a: bool):
        def handler(_chip, _gpio, level, _tick):
            if level > 1:          # lgpio watchdog tick, not a real edge
                return
            wheel.edge(is_channel_a, level)
        return handler

    def counts(self) -> tuple[int, int]:
        return self.left.counts, self.right.counts

    def close(self) -> None:
        for cb in self._callbacks:
            try:
                cb.cancel()
            except Exception:
                pass
        self._callbacks.clear()
        for pin in self._claimed:
            gpio.free(pin)
        self._claimed.clear()
        self.available = False
