#!/usr/bin/env python3
"""RaspTank2 -- rear motor diagnosis, straight from the terminal.

Drives one or both rear motors at a fixed PWM duty for a fixed time and
prints each encoder's counts every half second. It writes the H-bridge
directly, so the cliff sensor, the sonars, the speed cap and the deadband
mapping are ALL bypassed: the number you give is the duty the motor gets.
Lift the wheels off the floor first.

Stop the firmware so the two don't fight over the motor driver and the
encoder pins:

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/motor_diag.py --motor right --duty 100 --seconds 5
    sudo systemctl start rasptank

Options:
    --motor left|right|both   which rear motor (default both)
    --duty 0-100              PWM duty in percent (default 60)
    --seconds 0.5-10          run time, hard-capped at 10 s (default 3)
    --reverse                 drive backwards

Ctrl+C stops at once. The motors are braked and released on every exit.
"""

import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

from rasptank import config  # noqa: E402
from rasptank.hal import encoders, motors, pca9685  # noqa: E402

MAX_SECONDS = 10.0
PORTS = {"left": (config.MOTOR_LEFT_PORT, config.MOTOR_LEFT_INVERT),
         "right": (config.MOTOR_RIGHT_PORT, config.MOTOR_RIGHT_INVERT)}


def set_motor(name: str, throttle: float) -> None:
    port, invert = PORTS[name]
    motors._set_port(port, -throttle if invert else throttle)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--motor", choices=("left", "right", "both"), default="both")
    parser.add_argument("--duty", type=float, default=60.0)
    parser.add_argument("--seconds", type=float, default=3.0)
    parser.add_argument("--reverse", action="store_true")
    args = parser.parse_args()

    duty = max(0.0, min(100.0, args.duty))
    seconds = max(0.5, min(MAX_SECONDS, args.seconds))
    names = ("left", "right") if args.motor == "both" else (args.motor,)
    throttle = (-1.0 if args.reverse else 1.0) * duty / 100.0

    pca9685.device()
    enc = encoders.device()
    if not enc.available:
        print(f"encoders unavailable: {enc.blocked or ''}")
        print("(is the firmware still running? sudo systemctl stop rasptank)")
    direction = "BACKWARD" if args.reverse else "forward"
    print(f"{' + '.join(names)} motor(s) {direction} at {duty:.0f}% duty for {seconds:.1f} s")
    print(f"  left = port {PORTS['left'][0]}, right = port {PORTS['right'][0]}")
    input("Wheels lifted? Press Enter to start, Ctrl+C to abort ... ")

    enc.reset()
    start = time.monotonic()
    last = {"left": 0, "right": 0}
    print(f"{'time':>5}  {'left counts/s':>14}  {'right counts/s':>15}")
    try:
        for name in names:
            set_motor(name, throttle)
        while time.monotonic() - start < seconds:
            time.sleep(0.5)
            counts = enc.snapshot()["counts"]
            rates = {k: (counts[k] - last[k]) * 2 for k in last}
            last = dict(counts)
            print(f"{time.monotonic() - start:5.1f}  {rates['left']:14d}  {rates['right']:15d}")
    except KeyboardInterrupt:
        print("\naborted")
    finally:
        for name in ("left", "right"):
            set_motor(name, 0.0)          # brake
        time.sleep(0.3)
        motors.coast()
        snap = enc.snapshot()
        elapsed = time.monotonic() - start
        print(f"total in {elapsed:.1f} s: left {snap['counts']['left']}  right {snap['counts']['right']}"
              f"   skipped left {snap['skipped']['left']} right {snap['skipped']['right']}")
        encoders.shutdown()


if __name__ == "__main__":
    main()
