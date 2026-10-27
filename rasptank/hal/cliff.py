"""
Cliff sensor -- Sharp GP2Y0A21 on ADS1115 A1.

The Sharp outputs a higher voltage the closer something is, so floor visible
reads high and a drop reads low. Calibrated on this tank at 23 cm lens
height and 44 degrees: floor 0.72-0.74 V, an 8 cm step 0.28 V, threshold
0.50 V with a 0.22 V margin either side -- about 40 standard deviations, so
a false trip is not realistically reachable.

Geometry and timing:

    beam lands 22.3 cm ahead of the tracks
    brake slide from full speed          -8.0 cm
    travel while confirming 4 samples    -4.6 cm
    spare                                 9.7 cm

That budget is why the confirm count is 4 and not more. A reading is taken
roughly every 12 ms (one ADS1115 conversion at 128 SPS plus bus overhead),
so four consecutive sub-threshold samples take about 49 ms.

Health checking without a pulldown resistor:

A disconnected sensor floats at about 0.70 V -- above the threshold -- so a
dead sensor reads as clean floor and the reflex never fires. The proper fix
is a 1 MOhm resistor from A1 to GND, which pulls a disconnected input to
near zero and makes every failure read as a permanent cliff. That is not
fitted yet, so this module infers it from noise instead: a live sensor has a
standard deviation around 0.004-0.012 V, while the floating input wandered
at 0.0235 V across a 0.146 V range. The separation is only about 2x, so this
is a weaker guard than the resistor and is documented as such.

Note a failed Sharp (usually the emitter LED) drives its output low, which
reads as a cliff and already fails safe. Only an open signal line is a
problem.
"""

from __future__ import annotations

import logging
import statistics
import threading
import time
from collections import deque

from . import adc, encoders
from .. import config

log = logging.getLogger(__name__)


class CliffSensor(threading.Thread):
    """Polls A1 continuously and publishes whether there is a drop ahead.

    Behaviours read `detected` as an instant attribute lookup, the same way
    they read the ranger, so a reflex loop can check it every few
    milliseconds without paying for a conversion each time.
    """

    daemon = True

    def __init__(self) -> None:
        super().__init__(name="cliff")
        self.enabled = bool(getattr(config, "CLIFF_ENABLED", False))
        self.voltage: float | None = None
        self.detected = False           # sensor currently sees a drop
        self.latched = False            # a drop was seen and we have not moved away
        self.healthy = False
        self._latch_mark: tuple[float, float] | None = None
        self._latched_at = 0.0
        self.fault = "no reading yet"
        self.updated_at = 0.0
        self._below = 0                 # consecutive sub-threshold readings
        self._above = 0
        self._window: deque[float] = deque(maxlen=20)
        self._spikes = 0                # readings discarded as implausible
        self._running = True
        self._adc = None
        self._battery = None
        self.bypassed = False           # guard off: battery too low to trust it

    # -- public ------------------------------------------------------------
    @property
    def fresh(self) -> bool:
        return (time.monotonic() - self.updated_at) < config.CLIFF_STALE_SECONDS

    def safe_to_advance(self) -> bool:
        """True only when the sensor is working and sees floor.

        Deliberately fails closed. An unhealthy or stale sensor returns
        False, so a behaviour that cannot see the floor does not drive over
        it -- the same reasoning as the ranger returning None rather than a
        distance.
        """
        if not self.enabled:
            return True                 # feature off: do not block driving
        if self.bypassed:
            return True                 # see _update_bypass: readings untrusted
        if not self.healthy or not self.fresh:
            return False
        # The latch is the part that matters. Braking from the reflex leaves
        # the beam right on the boundary, where readings straddle the
        # threshold and `detected` clears on its own. Without a latch the
        # robot sits one button press from the drop with a sensor reporting
        # floor, and repeated presses walk it over the edge a few cm at a
        # time. The latch only releases once the encoders show the robot
        # has reversed or turned away.
        return not (self.detected or self.latched)

    def _update_bypass(self) -> None:
        """Turn the guard off while the pack is too flat to trust it.

        The sensor shares the 5 V rail with everything else; on a sagging
        pack its floor reading collapses toward the threshold and the guard
        latches on a cliff that is not there, leaving the car able to
        reverse but not advance. The owner's call is to keep driving with
        the guard off and a flashing warning, rather than be held still by
        a reading that means nothing.

        Hysteresis, because a pack hovering on the limit would otherwise
        switch the guard on and off several times a second.
        """
        voltage = self._battery.voltage if self._battery else 0.0
        if not voltage:
            return                      # no battery reading: leave the guard on
        if not self.bypassed and voltage < config.CLIFF_MIN_BATTERY_V:
            self.bypassed = True
            # Whatever set the latch was measured on the same sagging rail.
            self.latched = False
            self._latch_mark = None
            log.warning("CLIFF GUARD OFF: battery %.2f V is below %.2f V, the "
                        "Sharp's reading cannot be trusted. No fall protection.",
                        voltage, config.CLIFF_MIN_BATTERY_V)
        elif self.bypassed and voltage >= config.CLIFF_BATTERY_RESTORE_V:
            self.bypassed = False
            log.info("cliff guard back on: battery %.2f V", voltage)

    def reset(self) -> None:
        """Release the latch by hand, for when the robot has been picked up
        and moved and the encoders therefore saw nothing."""
        self.latched = False
        self._latch_mark = None
        log.info("cliff latch cleared manually")

    def _mark(self) -> None:
        enc = encoders.device()
        self._latch_mark = enc.distance() if enc.available else None
        self._latched_at = time.monotonic()

    def _moved_away(self) -> bool:
        """True once the robot has reversed or rotated enough since the trip."""
        if self._latch_mark is None:
            # No encoders: fall back to a timer, but only while the sensor
            # sees floor, and a long one. Better than a latch that can never
            # release, worse than the encoders.
            return (time.monotonic() - self._latched_at) > config.CLIFF_LATCH_FALLBACK_S
        left, right = encoders.device().distance()
        d_left = left - self._latch_mark[0]
        d_right = right - self._latch_mark[1]
        reversed_m = -(d_left + d_right) / 2.0
        # The car cannot spin. The wheel difference is just the outer wheel
        # of an arc, which says nothing about having turned away from the
        # edge -- only backing off does.
        return reversed_m >= config.CLIFF_CLEAR_REVERSE_M

    def blocks_forward(self) -> bool:
        """Whether forward motion should be refused right now.

        Deliberately blunter than safe_to_advance(). That one waits for four
        confirmed readings before it trips, which is right for the reflex --
        a single stray sample should not slam the brakes mid-drive. It is
        wrong for the button: at the edge the readings straddle the
        threshold, so the confirmed state flickers off and a press gets
        through.

        Here a SINGLE reading below the threshold is enough. Refusing a
        button press on a stray sample costs nothing; letting one through at
        a table edge costs the robot.
        """
        if not self.enabled:
            return False
        if self.bypassed:
            return False                # see _update_bypass: readings untrusted
        if not self.healthy or not self.fresh:
            return True                 # cannot see the floor: do not drive onto it
        if self.detected or self.latched:
            return True
        return self.voltage is not None and self.voltage < config.CLIFF_THRESHOLD_V

    def status(self) -> dict:
        return {
            "enabled": self.enabled,
            "bypassed": self.bypassed,
            "battery_v": round(self._battery.voltage, 2) if self._battery else None,
            "min_battery_v": config.CLIFF_MIN_BATTERY_V,
            "restore_battery_v": config.CLIFF_BATTERY_RESTORE_V,
            "detected": self.detected,
            "latched": self.latched,
            "blocks_forward": self.blocks_forward(),
            "spikes": self._spikes,
            "healthy": self.healthy,
            "fault": "" if self.healthy else self.fault,
            "voltage": round(self.voltage, 3) if self.voltage is not None else None,
            "threshold": config.CLIFF_THRESHOLD_V,
            "age": round(time.monotonic() - self.updated_at, 2) if self.updated_at else None,
        }

    # -- loop --------------------------------------------------------------
    def run(self) -> None:
        if not self.enabled:
            self.fault = "disabled in config"
            return
        self._battery = adc.battery()
        self._adc = self._battery.adc
        if not self._adc.available:
            self.fault = "ADC not available"
            log.warning("cliff sensor unavailable: %s", self.fault)
            return

        channel = config.CLIFF_ADC_CHANNEL
        threshold = config.CLIFF_THRESHOLD_V
        confirm = config.CLIFF_CONFIRM_SAMPLES
        misses = 0

        while self._running:
            self._update_bypass()
            voltage = self._adc.read_voltage(channel)
            if voltage is None:
                misses += 1
                if misses > 10:
                    self.healthy = False
                    self.fault = "ADC not responding"
                time.sleep(0.02)
                continue
            misses = 0

            # The GP2Y0A21 emits spurious high spikes when nothing is in
            # range: measured at 1.42 V over both a table edge and a shallow
            # drop, against a floor reading of 0.78. A spike decodes as
            # "something very close", which reads as solid floor -- so over
            # an edge the sensor alternates between genuine low readings and
            # false floor, and a button press landing on a spike gets
            # through. The beam path here is 33 cm, so anything implying a
            # much closer target is an artifact, not a measurement.
            if voltage > config.CLIFF_MAX_PLAUSIBLE_V:
                self._spikes += 1
                continue

            self.voltage = voltage
            self.updated_at = time.monotonic()
            self._window.append(voltage)

            # An open input wanders more than a steady live sensor does. Only
            # judged on a full window of readings that are ALL floor: a window
            # spanning the edge itself holds both ~1.3 V floor and ~0.15 V
            # void, whose spread dwarfs any noise limit, so the sensor used to
            # condemn its own wiring every time it found a genuine cliff.
            #
            # This no longer has to catch a disconnected sensor on its own.
            # Measured 2026-10-26, an unplugged A1 floats at 0.77-0.82 V,
            # which is below CLIFF_THRESHOLD_V and so already reads as a
            # cliff: a dead sensor fails safe and the robot refuses to
            # advance. That margin is only ~0.04 V, though, and noise cannot
            # back it up -- a real edge reads noisier (sd 0.019) than the
            # floating input (sd 0.009). The 1 MOhm pulldown from A1 to GND
            # is still the fix that makes this unambiguous.
            if (len(self._window) == self._window.maxlen
                    and min(self._window) >= threshold):
                spread = statistics.pstdev(self._window)
                # Proportional, not absolute: see CLIFF_NOISE_LIMIT_FRACTION.
                limit = (statistics.fmean(self._window)
                         * config.CLIFF_NOISE_LIMIT_FRACTION)
                if spread > limit:
                    if self.healthy:
                        log.warning("cliff sensor is thrashing (sd %.4f V on a "
                                    "%.2f V floor, limit %.4f)", spread,
                                    statistics.fmean(self._window), limit)
                    self.healthy = False
                    self.fault = ("erratic reading -- check the Sharp's wiring "
                                  "on ADS1115 A1")
                else:
                    if not self.healthy:
                        log.info("cliff sensor steady again (sd %.4f V)", spread)
                    self.healthy = True
                    self.fault = ""

            if voltage < threshold:
                self._below += 1
                self._above = 0
                # Latch on the FIRST low reading, not the confirmed fourth.
                # At an edge the readings straddle the threshold, so waiting
                # for four in a row means the latch may never set at all and
                # presses landing on a high sample get through.
                if not self.latched:
                    self.latched = True
                    self._mark()
                    log.warning("cliff latched at %.3f V (threshold %.2f)",
                                voltage, threshold)
                if self._below >= confirm and not self.detected:
                    self.detected = True
                    if not self.latched:
                        self.latched = True
                        self._mark()
                    log.warning("cliff detected: %.3f V below %.2f V "
                                "for %d readings", voltage, threshold, self._below)
            else:
                self._above += 1
                self._below = 0
                # Clearing needs the same confirmation as tripping, so a
                # single stray reflection off the floor below cannot make the
                # robot think the edge has gone away.
                if self.detected and self._above >= confirm:
                    self.detected = False
                    log.info("cliff sensor sees floor again: %.3f V "
                             "(latch %s)", voltage,
                             "held" if self.latched else "clear")
                if self.latched and not self.detected and self._moved_away():
                    self.latched = False
                    self._latch_mark = None
                    log.info("cliff latch released: robot has moved away")

            time.sleep(config.CLIFF_POLL_SECONDS)

    def shutdown(self) -> None:
        self._running = False


_sensor: CliffSensor | None = None
_lock = threading.Lock()


def sensor() -> CliffSensor:
    global _sensor
    with _lock:
        if _sensor is None:
            item = CliffSensor()
            item.start()
            _sensor = item
    return _sensor


def shutdown() -> None:
    global _sensor
    with _lock:
        if _sensor is not None:
            _sensor.shutdown()
            _sensor = None
