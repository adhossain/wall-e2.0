#!/usr/bin/env python3
"""
RaspTank2 — encoder scale calibration, under power.

Drives straight, counts edges, asks how far it actually went, and works out
counts per metre for each side. Repeat runs show whether the two sides
disagree consistently (a real scale difference, use per-side values) or
randomly (track slip, use the average).

Hand-pushing back-drives the gearbox and makes the tracks skip teeth on the
sprockets, which is why the hand-pushed runs contradicted each other.

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python encoder_cal.py

SAFETY: the tracks run until you press Enter, hard cutoff after MAX_RUN_S.
Give it 3 metres of clear straight floor.
"""

from __future__ import annotations

import statistics
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))
try:
    from rasptank.hal import encoders, motors
except Exception as exc:
    sys.exit(f"Can't import the firmware HAL: {exc}\n"
             "Run with ~/rasptank2-trixie/.venv/bin/python")

MAX_RUN_S = 12.0
DEFAULT_SPEED = 60
GREEN, RED, YELLOW, DIM, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m"


def ask_float(prompt: str, default: float | None = None) -> float | None:
    while True:
        raw = input(prompt).strip()
        if not raw:
            return default
        try:
            return float(raw)
        except ValueError:
            print("  Enter a number.")


def one_run(enc, speed: float) -> tuple[float, float] | None:
    """Returns (left counts/m, right counts/m) for this run."""
    input(f"\n  Mark the floor at the front of the tracks.\n"
          f"  Press Enter to DRIVE at speed {speed:.0f} ...")

    enc.reset()
    time.sleep(0.05)

    timer = threading.Timer(MAX_RUN_S, lambda: (motors.stop(),
                                                print(f"\n  {YELLOW}Safety cutoff.{RESET}")))
    timer.start()
    motors.steer(speed, 0.0)
    try:
        input("  Press Enter to STOP ...")
    finally:
        timer.cancel()
        motors.stop()

    time.sleep(0.3)          # let the brake settle and the last edges land
    snap = enc.snapshot()
    left = snap["counts"]["left"]
    right = snap["counts"]["right"]
    skipped = snap["skipped"]
    print(f"  counts  left {left}  right {right}   skipped {skipped}")

    if skipped["left"] > 50 or skipped["right"] > 50:
        print(f"  {YELLOW}High skipped count — that channel is dropping edges.{RESET}")
    if left <= 0 or right <= 0:
        print(f"  {RED}A side counted zero or negative — check the invert flags.{RESET}")
        return None

    print(f"\n  Measure from your mark to the front of the car now.")
    print(f"  {DIM}This includes the brake slide, which is fine: the encoders")
    print(f"  counted it too.{RESET}")
    while True:
        metres = ask_float("  Distance in METRES, e.g. 1.23 (blank to discard): ")
        if not metres:
            print("  Discarded.")
            return None
        # Typing 123 for 1.23 m silently produced 28 counts/m once. A
        # calibration run is a couple of metres across a room, so anything
        # above 10 is centimetres, not metres.
        if metres > 10:
            suggest = metres / 100.0
            print(f"  {YELLOW}{metres:.0f} m is longer than a room -- did you mean "
                  f"{suggest:.2f} m ({metres:.0f} cm)?{RESET}")
            if input("  type y to use that, anything else to retype: ").strip().lower() == "y":
                metres = suggest
            else:
                continue
        break

    lcm, rcm = left / metres, right / metres
    print(f"  -> left {GREEN}{lcm:.0f}{RESET} counts/m, "
          f"right {GREEN}{rcm:.0f}{RESET} counts/m   "
          f"(ratio {lcm / rcm:.3f})")
    # A 1:48 gearbox with a quadrature encoder lands in the thousands.
    # Anything far outside that is a mistyped distance, not a measurement.
    if not 500 <= min(lcm, rcm) <= 50000:
        print(f"  {RED}That is not a plausible counts/m -- expect roughly "
              f"1000-10000.{RESET}")
        print(f"  {DIM}Check the distance you entered was in metres.{RESET}")
        if input("  keep this run anyway? [y/N] ").strip().lower() != "y":
            print("  Discarded.")
            return None
    return (lcm, rcm)


def verdict(runs: list[tuple[float, float]]) -> None:
    print(f"\n{'=' * 64}\nRESULT\n{'=' * 64}")
    lefts = [r[0] for r in runs]
    rights = [r[1] for r in runs]
    ratios = [l / r for l, r in runs]

    for name, vals in (("left", lefts), ("right", rights)):
        mean = statistics.fmean(vals)
        spread = (max(vals) - min(vals)) / mean * 100 if mean else 0
        print(f"  {name:<6} {mean:7.0f} counts/m   "
              f"run-to-run spread {spread:.1f}%")

    ratio_mean = statistics.fmean(ratios)
    ratio_spread = max(ratios) - min(ratios)
    print(f"\n  left/right ratio  {ratio_mean:.3f}  "
          f"(varies by {ratio_spread:.3f} across runs)")

    if len(runs) < 2:
        print(f"\n  {YELLOW}One run only — do at least three before trusting this.{RESET}")
        return

    if ratio_spread < 0.03:
        print(f"\n  {GREEN}Consistent.{RESET} The sides genuinely differ by "
              f"{abs(1 - ratio_mean) * 100:.1f}%. Use the per-side values:")
        print(f"    ENCODER_COUNTS_PER_M_LEFT  = {statistics.fmean(lefts):.0f}")
        print(f"    ENCODER_COUNTS_PER_M_RIGHT = {statistics.fmean(rights):.0f}")
    else:
        combined = statistics.fmean(lefts + rights)
        print(f"\n  {YELLOW}Ratio moves between runs — that is slip, not scale.{RESET}")
        print(f"  Per-side numbers are not meaningful. Use the same value both sides:")
        print(f"    ENCODER_COUNTS_PER_M_LEFT  = {combined:.0f}")
        print(f"    ENCODER_COUNTS_PER_M_RIGHT = {combined:.0f}")
        print(f"\n  {DIM}Expect odometry drift proportional to that spread. The IMU")
        print(f"  yaw is what corrects it.{RESET}")


def wait_for_guards(timeout: float = 12.0) -> None:
    """Let the cliff and sonar threads produce a first reading.

    They start with nothing measured, and both guards fail closed on "no
    reading yet" -- so the first run of a freshly started tool was refused
    with "cliff ahead" or "front sonar unusable" before anything had
    actually looked at the floor. The guards stay ARMED; this only waits
    for them to be able to answer.
    """
    from rasptank.hal import cliff, gpio_devices

    sensor = cliff.sensor()
    ranger = gpio_devices.ranger()
    print("\n  waiting for the cliff sensor and sonars to come up ...")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        cliff_ok = (not sensor.enabled) or sensor.bypassed or sensor.healthy
        front_ok = ranger.value("front") is not None
        if cliff_ok and front_ok:
            state = "bypassed (low battery)" if sensor.bypassed else f"{sensor.voltage} V"
            print(f"    cliff {state}, front sonar {ranger.value('front'):.0f} cm -- ready")
            return
        time.sleep(0.3)
    print(f"    STILL NOT READY after {timeout:.0f} s:")
    print(f"      cliff   healthy={sensor.healthy} bypassed={sensor.bypassed} "
          f"fault={sensor.status()['fault']!r}")
    print(f"      front   {ranger.status()['front']['fault'] or 'ok'}")
    print("    Runs will be refused until these clear. Ctrl+C and fix them,")
    print("    or carry on if you expect them to settle.")


def main() -> None:
    print(f"{'=' * 64}\nEncoder scale calibration\n{'=' * 64}")
    print("  Stop the firmware first:  sudo systemctl stop rasptank")
    print("  Three metres of clear straight floor. Three runs minimum.")

    enc = encoders.device()
    print(f"\n  encoders available: {enc.available}  {enc.blocked or ''}")
    if not enc.available:
        sys.exit("  Encoders unavailable, nothing to calibrate.")

    wait_for_guards()

    runs: list[tuple[float, float]] = []
    try:
        while True:
            speed = ask_float(f"\n  Speed 0-100 [{DEFAULT_SPEED}], blank to finish: ",
                              None if runs else DEFAULT_SPEED)
            if speed is None:
                break
            result = one_run(enc, max(0.0, min(100.0, speed)))
            if result:
                runs.append(result)
    finally:
        motors.shutdown()
        encoders.shutdown()

    if runs:
        verdict(runs)
    else:
        print("\n  No runs recorded.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        try:
            motors.shutdown()
            encoders.shutdown()
        except Exception:
            pass
        print("\nAborted, motors stopped.")
