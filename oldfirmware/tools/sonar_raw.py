#!/usr/bin/env python3
"""RaspTank2 -- raw HC-SR04 check, bypassing the firmware.

Fires each sonar's trigger and times its echo pin directly with lgpio, then
says how it failed if it did. Moves nothing. The firmware holds these pins,
so stop it first:

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/sonar_raw.py
    sudo systemctl start rasptank

Results per sensor:
    distance          working
    echo never rose   no power, no GND, trigger on the wrong pin, or a dead module
    echo stuck high   echo shorted to VCC, or the module is hung -- power-cycle it
"""

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

import lgpio  # noqa: E402

from rasptank import config  # noqa: E402

SENSORS = {"front": (config.ULTRASONIC_TRIG, config.ULTRASONIC_ECHO),
           "rear": (config.ULTRASONIC_REAR_TRIG, config.ULTRASONIC_REAR_ECHO)}
PINGS = 10
TIMEOUT_S = 0.03                  # ~5 m round trip


def wait_level(chip, pin, level, deadline):
    while lgpio.gpio_read(chip, pin) != level:
        if time.perf_counter() > deadline:
            return None
    return time.perf_counter()


def ping(chip, trig, echo) -> str:
    if lgpio.gpio_read(chip, echo):
        return "echo stuck high"
    lgpio.gpio_write(chip, trig, 1)
    time.sleep(0.00001)
    lgpio.gpio_write(chip, trig, 0)
    rose = wait_level(chip, echo, 1, time.perf_counter() + TIMEOUT_S)
    if rose is None:
        return "echo never rose"
    fell = wait_level(chip, echo, 0, rose + TIMEOUT_S)
    if fell is None:
        return "echo stuck high"
    return f"{(fell - rose) * 34300 / 2:6.1f} cm"


def main() -> None:
    chip = lgpio.gpiochip_open(0)
    try:
        for name, (trig, echo) in SENSORS.items():
            try:
                lgpio.gpio_claim_output(chip, trig, 0)
                lgpio.gpio_claim_input(chip, echo)
            except lgpio.error as exc:
                print(f"{name}: cannot claim GPIO{trig}/GPIO{echo}: {exc}")
                print("  (is the firmware still running? sudo systemctl stop rasptank)")
                continue
            results = []
            for _ in range(PINGS):
                results.append(ping(chip, trig, echo))
                time.sleep(0.06)
            good = sum(r.endswith("cm") for r in results)
            print(f"{name} (trig GPIO{trig}, echo GPIO{echo}): {good}/{PINGS} good")
            print("   " + " | ".join(results))
            lgpio.gpio_free(chip, trig)
            lgpio.gpio_free(chip, echo)
    finally:
        lgpio.gpiochip_close(chip)


if __name__ == "__main__":
    main()
