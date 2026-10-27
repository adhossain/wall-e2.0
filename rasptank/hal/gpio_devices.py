"""
Everything that hangs off a plain GPIO pin.

On Trixie gpiozero defaults to the lgpio backend, which talks to
/dev/gpiochip* through the kernel. That has one consequence worth knowing:
a pin already claimed by another kernel driver (SPI, I2C) cannot be
claimed here, and you get "GPIO busy" rather than silent corruption. Every
device below fails soft and reports why, so one missing module never takes
the whole robot down.
"""

from __future__ import annotations

import logging
import threading
import time

from .. import config

log = logging.getLogger(__name__)


def _explain(exc: Exception) -> str:
    """Turn lgpio's terse errors into something actionable."""
    text = str(exc)
    if "busy" in text.lower():
        return (f"{text} -- another process already holds this pin. "
                "Usually the firmware itself: sudo systemctl stop rasptank")
    return text

try:
    from gpiozero import LED, DistanceSensor, DigitalInputDevice, PWMOutputDevice, TonalBuzzer
    from gpiozero.tones import Tone
    GPIOZERO_ERROR = ""
except Exception as exc:  # pragma: no cover
    LED = DistanceSensor = DigitalInputDevice = PWMOutputDevice = TonalBuzzer = None
    Tone = None
    GPIOZERO_ERROR = str(exc)


# ---------------------------------------------------------------------------
# LED / switch ports
# ---------------------------------------------------------------------------
# Silence from an HC-SR04 -- no echo pulse at all -- means it is broken:
# even an empty room returns a max-range reading. The collision guard fails
# CLOSED on this, and only on this. A sensor merely pinned at max range
# cannot be told apart from open floor, so failing closed there would
# strand the robot in the middle of a room.
FAULT_SILENT = "sensor not responding"


class Switches:
    """The three 2-pin LED ports on the HAT."""

    def __init__(self) -> None:
        self.devices: dict[int, object] = {}
        self.blocked: dict[int, str] = {}
        self.state = {port: 0 for port in config.SWITCH_PINS}
        for port, pin in config.SWITCH_PINS.items():
            if config.WS2812_ENABLED and pin in config.SPI_RESERVED_PINS:
                self.blocked[port] = f"GPIO{pin} is held by the SPI driver used for the WS2812 chain"
                continue
            if LED is None:
                self.blocked[port] = GPIOZERO_ERROR
                continue
            try:
                self.devices[port] = LED(pin)
            except Exception as exc:
                self.blocked[port] = _explain(exc)
                log.warning("switch port %s (GPIO%s) unavailable: %s", port, pin, _explain(exc))

    def set(self, port: int, on: bool) -> bool:
        device = self.devices.get(port)
        if device is None:
            return False
        device.on() if on else device.off()
        self.state[port] = 1 if on else 0
        return True

    def all_off(self) -> None:
        for port in list(self.devices):
            self.set(port, False)

    def status(self) -> dict:
        return {"state": dict(self.state), "blocked": dict(self.blocked)}


# ---------------------------------------------------------------------------
# Buzzer
# ---------------------------------------------------------------------------
HAPPY_BIRTHDAY = [
    ("G4", 0.3), ("G4", 0.3), ("A4", 0.3), ("G4", 0.3), ("C5", 0.3), ("B4", 0.6),
    ("G4", 0.3), ("G4", 0.3), ("A4", 0.3), ("G4", 0.3), ("D5", 0.3), ("C5", 0.6),
    ("G4", 0.3), ("G4", 0.3), ("C5", 0.3), ("B4", 0.3), ("C5", 0.3), ("B4", 0.3), ("A4", 0.6),
    ("F5", 0.3), ("F5", 0.3), ("B4", 0.3), ("C5", 0.3), ("D5", 0.3), ("C5", 0.6),
]
ALERT = [("C5", 0.12), (None, 0.06), ("C5", 0.12)]
CHIRP = [("E6", 0.06)]


class Buzzer:
    def __init__(self) -> None:
        self.device = None
        self.error = ""
        self._lock = threading.RLock()
        self._stop = threading.Event()
        if TonalBuzzer is None:
            self.error = GPIOZERO_ERROR
            return
        try:
            self.device = TonalBuzzer(config.BUZZER_PIN)
        except Exception as exc:
            self.error = _explain(exc)
            log.warning("buzzer unavailable: %s", self.error)

    def play(self, tune, background: bool = True) -> None:
        if self.device is None:
            return
        if background:
            threading.Thread(target=self._play, args=(tune,), daemon=True).start()
        else:
            self._play(tune)

    def _play(self, tune) -> None:
        with self._lock:
            self._stop.clear()
            try:
                for note, duration in tune:
                    if self._stop.is_set():
                        break
                    if note is None:
                        self.device.stop()
                    else:
                        self.device.play(Tone(note))
                    if self._stop.wait(float(duration)):
                        break
            except Exception as exc:
                log.debug("buzzer error: %s", exc)
            finally:
                try:
                    self.device.stop()
                except Exception:
                    pass

    def stop(self) -> None:
        self._stop.set()
        if self.device is not None:
            try:
                self.device.stop()
            except Exception:
                pass

    def beep(self) -> None:
        self.play(CHIRP)

    def alert(self) -> None:
        self.play(ALERT)

    def song(self) -> None:
        self.play(HAPPY_BIRTHDAY)


# ---------------------------------------------------------------------------
# Ultrasonic
# ---------------------------------------------------------------------------
class Ultrasonic:
    def __init__(self, name: str = "front",
                 trigger: int | None = None, echo: int | None = None) -> None:
        self.name = name
        self.trigger = config.ULTRASONIC_TRIG if trigger is None else trigger
        self.echo = config.ULTRASONIC_ECHO if echo is None else echo
        self.sensor = None
        self.error = ""
        if DistanceSensor is None:
            self.error = GPIOZERO_ERROR
            return
        try:
            self.sensor = DistanceSensor(
                echo=self.echo,
                trigger=self.trigger,
                max_distance=config.ULTRASONIC_MAX_M,
                # queue_len=1 makes each read as fast as possible. Smoothing
                # happens in Ranger instead, where it does not cost latency.
                queue_len=1,
            )
        except Exception as exc:
            self.error = _explain(exc)
            log.warning("%s ultrasonic unavailable: %s", self.name, self.error)

    def distance_cm(self) -> float | None:
        if self.sensor is None:
            return None
        # gpiozero's DistanceSensor.distance blocks until an echo arrives.
        # With no HC-SR04 connected, that is forever. Read it in a thread
        # with a hard timeout so one missing sensor can never freeze the
        # entire robot.
        result = [None]
        def _read():
            try:
                result[0] = round(self.sensor.distance * 100.0, 1)
            except Exception:
                pass
        reader = threading.Thread(target=_read, daemon=True)
        reader.start()
        reader.join(timeout=0.5)
        return result[0]

    def stable_distance_cm(self, samples: int = 3) -> float | None:
        """Median of a few reads -- ultrasonics lie often enough to matter."""
        readings = [d for d in (self.distance_cm() for _ in range(samples)) if d is not None]
        if not readings:
            return None
        readings.sort()
        return readings[len(readings) // 2]


class _Channel:
    """Per-sensor state: health tracking and a small median window.

    Each sensor keeps its own pinned/good counters. Sharing them would mean
    a healthy front sensor masking a dead rear one, which is the failure
    this health check exists to catch.
    """

    def __init__(self, sensor: "Ultrasonic") -> None:
        self.sensor = sensor
        self.name = sensor.name
        self.distance: float | None = None
        self.updated_at = 0.0
        self.healthy = False
        self.fault = "no reading yet"
        self._pinned = 0
        self._good = 0
        self._misses = 0
        self._recent: list[float] = []

    @property
    def fresh(self) -> bool:
        return (time.monotonic() - self.updated_at) < config.RANGER_STALE_SECONDS

    def value(self) -> float | None:
        """Latest distance, or None if it cannot be trusted.

        Returns None rather than a number for an unhealthy sensor. A dead
        HC-SR04 does not fail loudly -- gpiozero reports maximum range, which
        looks exactly like open space, and a behaviour that believes it will
        drive into a wall at full speed.
        """
        if not self.healthy or not self.fresh:
            return None
        return self.distance

    def status(self) -> dict:
        return {
            "healthy": self.healthy,
            "fault": "" if self.healthy else self.fault,
            "distance": self.distance if self.healthy else None,
            "age": round(time.monotonic() - self.updated_at, 2) if self.updated_at else None,
        }

    def poll(self) -> None:
        """One reading, with health tracking. Called by the Ranger thread."""
        max_cm = config.ULTRASONIC_MAX_M * 100.0
        reading = self.sensor.distance_cm()

        if reading is None:
            self._misses += 1
            if self._misses > 20:
                self.healthy = False
                self.fault = FAULT_SILENT
            return
        self._misses = 0

        # A reading pinned at the maximum means no echo came back.
        # Occasionally that is genuine open space; sustained, it means the
        # sensor is disconnected, miswired or dead.
        if reading >= max_cm - 1.0:
            self._pinned += 1
            self._good = 0
            if self._pinned >= config.ULTRASONIC_PINNED_LIMIT:
                if self.healthy:
                    log.warning("%s ultrasonic pinned at max range for %d reads; "
                                "treating it as faulty", self.name, self._pinned)
                self.healthy = False
                self.fault = (f"no echo -- check the {self.name} HC-SR04 wiring "
                              f"(Trig=GPIO{self.sensor.trigger}, "
                              f"Echo=GPIO{self.sensor.echo})")
        else:
            # Recovery is deliberately slower than faulting. Trusting the
            # sensor again after one valid echo made it flap between faulty
            # and healthy about once a second in open space, and would let a
            # genuinely dead sensor be declared healthy on one stray
            # reflection -- the failure that drove the robot into walls.
            self._pinned = 0
            self._good += 1
            if not self.healthy:
                if self._good >= config.ULTRASONIC_RECOVERY_READS:
                    log.info("%s ultrasonic responding again after %d good reads",
                             self.name, self._good)
                    self.healthy = True
                    self.fault = ""
            else:
                self.fault = ""

        self._recent.append(reading)
        if len(self._recent) > 3:
            self._recent.pop(0)
        self.distance = sorted(self._recent)[len(self._recent) // 2]
        self.updated_at = time.monotonic()


class Ranger(threading.Thread):
    """Continuously polls the ultrasonic sensors in the background.

    This exists because reading an HC-SR04 on demand is slow -- a few
    hundred milliseconds with averaging -- and a behaviour that reads on
    demand drives *blind* for that whole time. At 45% throttle that is most
    of a metre per reading, which is why on-demand ranging walks straight
    into furniture.

    One thread rings the sensors in turn and publishes the latest values.
    Behaviours read them as instant attribute lookups, so they can check
    every few milliseconds and stop the moment something appears.

    Front and rear are interleaved rather than polled together: both work at
    40 kHz and can hear each other's bursts. Measured on this tank, a 30 ms
    gap gives 0.1-0.2 cm of spread, so they do not interfere at that spacing.

    The front sensor keeps the old attribute names so existing behaviours
    and telemetry keep working unchanged.
    """

    daemon = True

    def __init__(self, front: "Ultrasonic", rear: "Ultrasonic | None" = None) -> None:
        super().__init__(name="ranger")
        self.front = _Channel(front)
        self.rear = _Channel(rear) if rear is not None else None
        self.sensor = front                 # kept for compatibility
        self._running = True

    # -- front-facing compatibility ---------------------------------------
    @property
    def distance(self) -> float | None:
        return self.front.distance

    @property
    def healthy(self) -> bool:
        return self.front.healthy

    @property
    def fault(self) -> str:
        return self.front.fault

    @property
    def updated_at(self) -> float:
        return self.front.updated_at

    @property
    def fresh(self) -> bool:
        return self.front.fresh

    def value(self, which: str = "front") -> float | None:
        """Trusted distance for one sensor, or None.

        Behaviours reversing should ask for "rear"; anything asking for a
        sensor that is not fitted gets None, which they already treat as
        unknown and therefore unsafe.
        """
        if which == "rear":
            return self.rear.value() if self.rear else None
        return self.front.value()

    def status(self) -> dict:
        payload = dict(self.front.status())      # flat keys, as before
        payload["front"] = self.front.status()
        payload["rear"] = self.rear.status() if self.rear else {
            "healthy": False, "fault": "not fitted", "distance": None, "age": None,
        }
        return payload

    def run(self) -> None:
        channels = [c for c in (self.front, self.rear) if c is not None]
        for channel in channels:
            if channel.sensor.sensor is None:
                channel.fault = channel.sensor.error or "no ultrasonic sensor"

        live = [c for c in channels if c.sensor.sensor is not None]
        if not live:
            return

        gap = config.RANGER_INTERLEAVE_SECONDS
        while self._running:
            for channel in live:
                if not self._running:
                    break
                channel.poll()
                time.sleep(gap)

    def shutdown(self) -> None:
        self._running = False


# ---------------------------------------------------------------------------
# 2x RGB LED module headers (common anode)
# ---------------------------------------------------------------------------
class RgbLeds:
    def __init__(self) -> None:
        self.channels: dict[str, object] = {}
        self.error = ""
        if not config.RGB_ENABLED:
            self.error = "disabled in config (GPIO0/GPIO1 are the HAT ID EEPROM pins)"
            return
        if PWMOutputDevice is None:
            self.error = GPIOZERO_ERROR
            return
        try:
            for side, pins in (("left", config.RGB_LEFT), ("right", config.RGB_RIGHT)):
                for name, pin in pins.items():
                    self.channels[f"{side}_{name}"] = PWMOutputDevice(
                        pin, initial_value=1.0, frequency=2000
                    )
        except Exception as exc:
            self.error = _explain(exc)
            log.warning("RGB modules unavailable: %s", self.error)

    def set(self, r: int, g: int, b: int, side: str | None = None) -> None:
        if not self.channels:
            return
        sides = [side] if side else ["left", "right"]
        for one in sides:
            for name, value in (("r", r), ("g", g), ("b", b)):
                device = self.channels.get(f"{one}_{name}")
                if device is not None:
                    device.value = 1.0 - max(0, min(255, value)) / 255.0

    def off(self) -> None:
        self.set(0, 0, 0)


# ---------------------------------------------------------------------------
# Infrared illuminator (night vision)
# ---------------------------------------------------------------------------
class IrIlluminator:
    """Switchable IR LED array for a NoIR camera.

    Expects the LEDs behind a transistor or driver board -- a bare GPIO pin
    cannot supply the current an array needs.
    """

    def __init__(self) -> None:
        self.device = None
        self.error = ""
        self.on = False
        if not config.NIGHT_VISION_ENABLED:
            self.error = "disabled in config"
            return
        if LED is None:
            self.error = GPIOZERO_ERROR
            return
        pin = config.IR_LED_PIN
        if config.WS2812_ENABLED and pin in config.SPI_RESERVED_PINS:
            self.error = f"GPIO{pin} is held by the SPI driver used for the WS2812 chain"
            log.warning("IR illuminator unavailable: %s", self.error)
            return
        try:
            self.device = LED(pin, active_high=bool(config.IR_LED_ACTIVE_HIGH),
                              initial_value=False)
        except Exception as exc:
            self.error = _explain(exc)
            log.warning("IR illuminator unavailable: %s", self.error)

    def set(self, on: bool) -> bool:
        if self.device is None:
            return False
        self.device.on() if on else self.device.off()
        self.on = bool(on)
        return True

    @property
    def available(self) -> bool:
        return self.device is not None

    def status(self) -> dict:
        return {"available": self.available, "on": self.on, "error": self.error}


# ---------------------------------------------------------------------------
# Lazy singletons
# ---------------------------------------------------------------------------
_switches: Switches | None = None
_buzzer: Buzzer | None = None
_ultrasonic: Ultrasonic | None = None
_ultrasonic_rear: Ultrasonic | None = None
_rgb: RgbLeds | None = None
_illuminator: IrIlluminator | None = None
_ranger: Ranger | None = None
_lock = threading.RLock()


def switches() -> Switches:
    global _switches
    with _lock:
        if _switches is None:
            _switches = Switches()
    return _switches


def buzzer() -> Buzzer:
    global _buzzer
    with _lock:
        if _buzzer is None:
            _buzzer = Buzzer()
    return _buzzer


def ultrasonic() -> Ultrasonic:
    global _ultrasonic
    with _lock:
        if _ultrasonic is None:
            _ultrasonic = Ultrasonic("front")
    return _ultrasonic


def ultrasonic_rear() -> Ultrasonic | None:
    """Rear sensor, or None if it is switched off in config."""
    global _ultrasonic_rear
    if not getattr(config, "ULTRASONIC_REAR_ENABLED", False):
        return None
    with _lock:
        if _ultrasonic_rear is None:
            _ultrasonic_rear = Ultrasonic("rear",
                                          trigger=config.ULTRASONIC_REAR_TRIG,
                                          echo=config.ULTRASONIC_REAR_ECHO)
    return _ultrasonic_rear


def ranger() -> Ranger:
    global _ranger
    with _lock:
        if _ranger is None:
            item = Ranger(ultrasonic(), ultrasonic_rear())
            item.start()
            _ranger = item
    return _ranger


def rgb_leds() -> RgbLeds:
    global _rgb
    with _lock:
        if _rgb is None:
            _rgb = RgbLeds()
    return _rgb


def illuminator() -> IrIlluminator:
    global _illuminator
    with _lock:
        if _illuminator is None:
            _illuminator = IrIlluminator()
    return _illuminator
