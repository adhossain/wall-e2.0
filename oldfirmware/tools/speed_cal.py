#!/usr/bin/env python3
"""RaspTank2 -- top speed and brake slide (T-093f, T-093g).

These two feed the collision guard: it decides "if I brake now, will I
still hit it?" from COLLISION_TOP_SPEED_CMS and COLLISION_BRAKE_CM, the
slide scaling with speed squared. They are currently deliberately
pessimistic guesses (150 cm/s, 25 cm), so the guard stops ~48 cm short at
full speed. Measuring them tightens that up.

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/speed_cal.py

Needs 3-4 m of clear floor, wheels straight. Both guards are bypassed, so
NOTHING will stop the car but the run timer and you -- stay at the far end
and be ready to catch it.

Speed is measured by the encoders, so ENCODER_COUNTS_PER_M must be
measured FIRST (encoder_cal.py). The tool refuses to run otherwise.
"""

import argparse
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

from rasptank import config  # noqa: E402
from rasptank.hal import encoders, motors, pca9685  # noqa: E402

RUN_LIMIT_S = 4.0           # hard cap on how long the motors ever run
SETTLE_S = 1.2              # time allowed to reach a steady speed


def measure(enc, speed: float) -> tuple[float, float]:
    """Returns (top speed cm/s, brake slide cm) for one run."""
    enc.reset()
    time.sleep(0.05)
    motors._output(speed, speed)            # unguarded: see the docstring

    time.sleep(SETTLE_S)
    start_m = sum(enc.distance()) / 2.0
    t0 = time.monotonic()
    time.sleep(min(1.0, RUN_LIMIT_S - SETTLE_S))
    cruise_m = sum(enc.distance()) / 2.0
    elapsed = time.monotonic() - t0
    top_cms = (cruise_m - start_m) / elapsed * 100.0

    motors._output(0.0, 0.0)                # brake, both inputs high
    brake_start = sum(enc.distance()) / 2.0
    time.sleep(1.5)                         # let it come fully to rest
    slide_cm = (sum(enc.distance()) / 2.0 - brake_start) * 100.0
    motors.coast()
    return top_cms, slide_cm


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--speed", type=float, default=100.0,
                        help="commanded speed 0-100 (default 100)")
    parser.add_argument("--runs", type=int, default=3)
    args = parser.parse_args()

    if config.ENCODER_COUNTS_PER_M_LEFT == 5241:
        print("  WARNING: ENCODER_COUNTS_PER_M_LEFT is still the tank's 5241.")
        print("  Measure it first with encoder_cal.py or these numbers are wrong.")
        if input("  continue anyway? [y/N] ").strip().lower() != "y":
            sys.exit(0)

    pca9685.device()
    enc = encoders.device()
    if not enc.available:
        sys.exit(f"encoders unavailable: {enc.blocked or ''} "
                 "(is the firmware still running?)")

    print(f"\n  {args.runs} runs at speed {args.speed:.0f}, wheels straight.")
    print("  3-4 m of clear floor. NO GUARDS ARE ACTIVE -- be ready to catch it.")

    tops, slides = [], []
    try:
        for n in range(1, args.runs + 1):
            if input(f"\n  run {n}/{args.runs} -- type go: ").strip().lower() != "go":
                break
            top, slide = measure(enc, args.speed)
            tops.append(top)
            slides.append(slide)
            print(f"    top {top:6.1f} cm/s    brake slide {slide:5.1f} cm")
    except KeyboardInterrupt:
        print("\n  aborted")
    finally:
        try:
            motors._output(0.0, 0.0)
            time.sleep(0.2)
            motors.coast()
        except Exception:
            pass

    if not tops:
        return
    top = statistics.fmean(tops)
    slide = statistics.fmean(slides)
    print(f"\n{'=' * 56}")
    print(f"  COLLISION_TOP_SPEED_CMS = {top:.1f}     (now {config.COLLISION_TOP_SPEED_CMS})")
    print(f"  COLLISION_BRAKE_CM      = {slide:.1f}     (now {config.COLLISION_BRAKE_CM})")
    print(f"  spread: top {max(tops) - min(tops):.1f} cm/s, "
          f"slide {max(slides) - min(slides):.1f} cm")
    if args.speed < 100:
        print(f"\n  NOTE: measured at speed {args.speed:.0f}, not 100. "
              "COLLISION_TOP_SPEED_CMS must be the FULL-speed figure.")
    print(f"{'=' * 56}")


if __name__ == "__main__":
    main()
