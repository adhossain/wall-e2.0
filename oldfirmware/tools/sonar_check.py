#!/usr/bin/env python3
"""RaspTank2 -- live front and rear sonar readout, for aiming (T-093l).

Reads both HC-SR04s directly, five times a second, with a bar and a running
min/max so a wandering reading is obvious. Moves nothing.

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/sonar_check.py

What to check, and why each one matters:

  HEIGHT AND TILT   The beam spreads ~15 deg: ~13 cm wide at 50 cm, ~26 cm
                    at 1 m. Too low and it reads the floor and reports a
                    phantom obstacle; too high and it misses a doorsill or
                    the lip of a table.
  FLOOR STRIKE      Point it down open floor and walk back. The range where
                    the reading stops growing is where the beam hits the
                    floor -- that is the real ceiling on useful range.
  BUMPER OFFSET     COLLISION_MIN_CM is measured from the SENSOR. Measure
                    how far the sensor sits behind the bumper and add it.
  BLIND SPOTS       Try a chair leg, a table leg, a cloth bag, and a surface
                    angled past 45 deg. Anything it cannot see is a job for
                    the lidar, not the sonar.
  CROSSTALK         Cover one sensor and watch the other. If the covered one
                    changes the uncovered one's reading, they are hearing
                    each other and RANGER_INTERLEAVE_SECONDS needs raising.

Ctrl+C to stop.
"""

import sys
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

import lgpio  # noqa: E402

from rasptank import config  # noqa: E402

SENSORS = {"front": (config.ULTRASONIC_TRIG, config.ULTRASONIC_ECHO),
           "rear": (config.ULTRASONIC_REAR_TRIG, config.ULTRASONIC_REAR_ECHO)}
TIMEOUT_S = 0.03                  # ~5 m round trip
MAX_CM = config.ULTRASONIC_MAX_M * 100.0


def wait(chip, pin, level, deadline):
    while lgpio.gpio_read(chip, pin) != level:
        if time.perf_counter() > deadline:
            return None
    return time.perf_counter()


def ping(chip, trig, echo) -> float | None:
    if lgpio.gpio_read(chip, echo):
        return None                        # echo stuck high
    lgpio.gpio_write(chip, trig, 1)
    time.sleep(0.00001)
    lgpio.gpio_write(chip, trig, 0)
    rose = wait(chip, echo, 1, time.perf_counter() + TIMEOUT_S)
    if rose is None:
        return None
    fell = wait(chip, echo, 0, rose + TIMEOUT_S)
    if fell is None:
        return None
    return (fell - rose) * 34300 / 2


def main() -> None:
    chip = lgpio.gpiochip_open(0)
    history = {name: deque(maxlen=40) for name in SENSORS}
    try:
        for trig, echo in SENSORS.values():
            lgpio.gpio_claim_output(chip, trig, 0)
            lgpio.gpio_claim_input(chip, echo)
        print(f"  interleaving {config.RANGER_INTERLEAVE_SECONDS * 1000:.0f} ms, "
              f"max range {MAX_CM:.0f} cm.  Ctrl+C to stop.\n")
        while True:
            line = []
            for name, (trig, echo) in SENSORS.items():
                value = ping(chip, trig, echo)
                time.sleep(config.RANGER_INTERLEAVE_SECONDS)
                if value is None:
                    line.append(f"{name:5} {'--':>7}  no echo        ")
                    continue
                history[name].append(value)
                lo, hi = min(history[name]), max(history[name])
                pinned = " PINNED" if value >= MAX_CM - 1.0 else ""
                bar = "#" * min(30, int(value / 5))
                line.append(f"{name:5} {value:6.1f}cm [{lo:5.1f}-{hi:5.1f}]{pinned} {bar}")
            print("   ".join(line))
            time.sleep(0.2)
    except KeyboardInterrupt:
        print()
    finally:
        for trig, echo in SENSORS.values():
            try:
                lgpio.gpio_free(chip, trig)
                lgpio.gpio_free(chip, echo)
            except lgpio.error:
                pass
        lgpio.gpiochip_close(chip)


if __name__ == "__main__":
    main()
