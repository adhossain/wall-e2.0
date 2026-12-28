"""
State of charge for the 2S Li-ion pack, from voltage AND current.

A pack's voltage only says how full it is at rest. Under load it sags by
current x internal resistance (1.2 A x ~0.15 ohm = ~0.2 V on this robot),
and on the charger it is pushed UP by the same amount -- which is why the old
straight line from 6.0 to 7.7 V read "96 %" on a half-empty pack that was
charging. So:

    rest voltage = measured - (amps into the pack) x internal resistance

then a typical Li-ion (NMC 18650) open-circuit curve turns the rest voltage
of one cell into a percentage. Smoothed over ~30 s, so a motor start doesn't
make it jump. 100 % only when the charger has actually finished: the cells
near 4.2 V and the current into them tapered off.

It also counts amp-hours drawn since the last full charge -- with the
battery log, that measures the pack's real capacity and shows whether it is
fading.

Coulomb mode (LTC2944, Dec 2026): when update() gets counter_ah (the gauge
chip's running amp-hour count, + = into the pack) and a capacity, the
percentage comes from the amp-hours, not the voltage: 100 % at the last full
charge, minus what has been drawn since. It no longer jumps when the charger
is plugged in or a motor starts. If the count and the resting voltage
disagree by more than resync_pct for resync_s (a chip that lost power, a wrong
capacity), off the charger and with little current flowing (so the resting
voltage can be trusted), the count is re-synced to the voltage.
"""

from __future__ import annotations

import math
import time

# Resting voltage of one cell -> percent. Typical NMC 18650 curve.
OCV_CURVE = ((3.27, 0), (3.61, 5), (3.69, 10), (3.71, 15), (3.73, 20), (3.75, 25),
             (3.77, 30), (3.79, 35), (3.80, 40), (3.82, 45), (3.84, 50), (3.85, 55),
             (3.87, 60), (3.91, 65), (3.95, 70), (3.98, 75), (4.02, 80), (4.08, 85),
             (4.11, 90), (4.15, 95), (4.20, 100))


def percent_from_cell(volts: float) -> float:
    """Interpolate the curve; clamps to 0..100."""
    if volts <= OCV_CURVE[0][0]:
        return 0.0
    for (v0, p0), (v1, p1) in zip(OCV_CURVE, OCV_CURVE[1:]):
        if volts <= v1:
            return p0 + (p1 - p0) * (volts - v0) / (v1 - v0)
    return 100.0


class Gauge:
    def __init__(self, cells: int = 2, internal_ohm: float = 0.15, smooth_s: float = 30.0,
                 full_cell_v: float = 4.15, full_taper_a: float = 0.15,
                 capacity_ah: float = 0.0, resync_pct: float = 25.0, resync_s: float = 600.0,
                 resync_max_a: float = 0.6) -> None:
        self.cells = max(1, int(cells))
        self.internal_ohm = float(internal_ohm)
        self.smooth_s = float(smooth_s)
        self.full_cell_v = float(full_cell_v)
        self.full_taper_a = float(full_taper_a)
        self.rest_v = math.nan          # smoothed, whole pack
        self.percent = 0
        self.ah_since_full = 0.0        # drawn out of the pack since the charger last finished
        self.full = False               # the charger has finished (until it is unplugged)
        self.events: list[str] = []     # "full", "charger on", "charger off" -- for the log
        self.capacity_ah = float(capacity_ah)
        self.resync_pct = float(resync_pct)
        self.resync_s = float(resync_s)
        self.resync_max_a = float(resync_max_a)
        self._disagree_since = None
        self.coulomb = False            # the last update had a gauge-chip count
        self._counter = None
        self._at = None
        self._started = None
        self._was_charging = None

    def update(self, voltage: float, net_a: float, charging: bool | None,
               now: float | None = None, counter_ah: float | None = None) -> int:
        """voltage: measured pack volts. net_a: amps INTO the pack (+ charging,
        - discharging; nan if unknown). charging: the charger is delivering.
        counter_ah: a gauge chip's amp-hour count (+ into the pack), or None."""
        now = time.monotonic() if now is None else now
        if self._started is None:
            self._started = now
        dt = 0.0 if self._at is None else max(0.0, min(120.0, now - self._at))
        self._at = now
        known = not math.isnan(net_a)
        rest = voltage - (net_a * self.internal_ohm if known else 0.0)
        if math.isnan(self.rest_v) or dt == 0.0:
            self.rest_v = rest
        else:
            alpha = dt / (self.smooth_s + dt)
            self.rest_v += alpha * (rest - self.rest_v)
        self.coulomb = counter_ah is not None and self.capacity_ah > 0
        if counter_ah is not None:
            if self._counter is not None:
                self.ah_since_full = max(0.0, self.ah_since_full - (counter_ah - self._counter))
            self._counter = counter_ah
        elif known:
            self._counter = None
            self.ah_since_full = max(0.0, self.ah_since_full - net_a * dt / 3600.0)

        if charging is not None and self._was_charging is not None and charging != self._was_charging:
            self.events.append("charger on" if charging else "charger off")
            if not charging:
                self.full = False
        self._was_charging = charging

        cell = self.rest_v / self.cells
        estimate = percent_from_cell(cell)
        if self.coulomb:
            counted = 100.0 * (1.0 - self.ah_since_full / self.capacity_ah)
            quiet = not charging and known and abs(net_a) < self.resync_max_a
            if quiet and abs(counted - estimate) > self.resync_pct:
                if self._disagree_since is None:
                    self._disagree_since = now
                if now - self._disagree_since >= self.resync_s:
                    self.ah_since_full = self.capacity_ah * (1.0 - estimate / 100.0)
                    self.events.append(f"resync to voltage ({counted:.0f} -> {estimate:.0f} %)")
                    counted = estimate
                    self._disagree_since = None
            else:
                self._disagree_since = None
            estimate = counted
        if charging:
            # Done when the cells are near 4.2 V and hardly any current still
            # goes in (the charger tapering in its constant-voltage phase).
            if (not self.full and voltage / self.cells >= self.full_cell_v and known
                    and net_a < self.full_taper_a):
                self.full = True
                self.ah_since_full = 0.0
                self.events.append("full")
            estimate = 100.0 if self.full else min(estimate, 99.0)
        elif self.percent and not charging and not self.coulomb and now - self._started > 120.0:
            # Off the charger the charge can only go down; a reading that
            # creeps up (load dropped, pack relaxing) is held at the old value.
            # Not in the first two minutes, so a start under a heavy load
            # can't pin it low.
            estimate = min(estimate, self.percent + 0.4)
        self.percent = int(round(max(0.0, min(100.0, estimate))))
        return self.percent

    def take_events(self) -> list[str]:
        events, self.events = self.events, []
        return events


def time_estimates(percent: float, net_a: float, capacity_ah: float, reserve_pct: float = 10.0,
                   idle_a: float = 0.05, taper_factor: float = 1.15, max_h: float = 48.0) -> dict:
    """Minutes to full (charging) or left to run (discharging), from the battery %,
    the SMOOTHED net current (+ into the battery) and the pack's capacity.

    Charging: the missing amp-hours at today's rate, stretched by taper_factor for the
    slow constant-voltage end. Running: the amp-hours above reserve_pct (the low-battery
    warning sits there) at today's draw. None when the current is too small to say."""
    out = {"time_to_full_min": None, "time_left_min": None}
    if capacity_ah <= 0 or math.isnan(net_a) or math.isnan(percent):
        return out
    if net_a > idle_a:
        missing = capacity_ah * max(0.0, 100.0 - percent) / 100.0
        hours = missing / net_a * taper_factor
        out["time_to_full_min"] = round(min(max_h, hours) * 60)
    elif net_a < -idle_a:
        usable = capacity_ah * max(0.0, percent - reserve_pct) / 100.0
        hours = usable / -net_a
        out["time_left_min"] = round(min(max_h, hours) * 60)
    return out
