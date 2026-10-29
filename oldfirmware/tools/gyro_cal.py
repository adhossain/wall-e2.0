#!/usr/bin/env python3
"""RaspTank2 -- gyro bias and noise, for the heading loop (T-093h/i).

Measures what the yaw filter has to cope with on THIS chassis. The tank's
figures do not carry over: track links shook the frame hard enough that the
raw rate swung +/-5 deg/s around a 3 deg/s drift signal, which is why
DRIVE_YAW_SMOOTHING ended up at 0.15. Rubber wheels should be far quieter,
and an over-filtered signal costs the loop ~0.28 s of lag it may not need.

Run the filter test BEFORE tuning DRIVE_STEER_KP/KI -- gains tuned against
the wrong filter will weave.

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/gyro_cal.py            # at rest
    ~/rasptank2-trixie/.venv/bin/python ~/gyro_cal.py --drive 50 # under power

--drive runs both rear wheels at that speed, wheels straight, for the
sample window. PUT THE CAR ON BLOCKS: it will try to drive away otherwise.
Guards are bypassed -- the car is on blocks and the cliff ADC is shared.
"""

import argparse
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

from rasptank import config  # noqa: E402
from rasptank.hal import imu as imu_module  # noqa: E402

SECONDS = 10.0


def collect(sensor, seconds: float, rate_hz: float) -> list[float]:
    period = 1.0 / rate_hz
    deadline = time.monotonic() + seconds
    samples = []
    while time.monotonic() < deadline:
        samples.append(sensor.gyro[2])
        time.sleep(period)
    return samples


def ema(samples: list[float], alpha: float) -> list[float]:
    out, value = [], samples[0]
    for s in samples:
        value = alpha * s + (1.0 - alpha) * value
        out.append(value)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--drive", type=float, default=0.0,
                        help="rear wheel speed 0-100 while sampling (car ON BLOCKS)")
    parser.add_argument("--seconds", type=float, default=SECONDS)
    args = parser.parse_args()

    sensor = imu_module.imu()
    if not sensor.available:
        sys.exit("IMU unavailable -- is the firmware still running?")

    rate = config.DRIVE_SAMPLE_HZ
    moving = args.drive > 0
    if moving:
        from rasptank.hal import motors, pca9685
        pca9685.device()
        print(f"\n  *** CAR ON BLOCKS? rear wheels will run at {args.drive:.0f}% "
              f"for {args.seconds:.0f} s ***")
        if input("  type yes to run: ").strip().lower() != "yes":
            sys.exit("aborted")
        motors._output(args.drive, args.drive)      # unguarded: on blocks
        time.sleep(0.5)                             # let the current settle

    print(f"  sampling gyro Z at {rate:.0f} Hz for {args.seconds:.0f} s ...")
    try:
        samples = collect(sensor, args.seconds, rate)
    finally:
        if moving:
            from rasptank.hal import motors
            motors._output(0.0, 0.0)
            time.sleep(0.3)
            motors.coast()

    mean = statistics.fmean(samples)
    sd = statistics.pstdev(samples)
    peak = max(abs(s - mean) for s in samples)
    print(f"\n  {len(samples)} samples, {'DRIVING' if moving else 'at rest'}")
    print(f"    mean  {mean:+.3f} deg/s   <- bias, if at rest")
    print(f"    sd    {sd:.3f} deg/s")
    print(f"    peak  {peak:.3f} deg/s from the mean")

    if not moving:
        print(f"\n  ODOM_GYRO_DEADBAND is {config.ODOM_GYRO_DEADBAND}, "
              f"DRIVE_YAW_DEADBAND is {config.DRIVE_YAW_DEADBAND}")
        print(f"  Suggested deadband (3x sd): {max(0.05, 3 * sd):.2f} deg/s")
        # Integrated over the whole turn, not a handful of instantaneous
        # readings: a 3 s window of numbers printed with no warning gave the
        # operator no chance to turn, and single samples sit in the noise.
        print("\n  SIGN CHECK")
        print("  You will have 6 seconds. Turn the whole car a quarter turn")
        print("  to the LEFT (counter-clockwise seen from above), smoothly.")
        input("  Press Enter when you are ready to turn ... ")
        print("  TURN LEFT NOW ...")
        turn = collect(sensor, 6.0, rate)
        rotated = sum(turn) / rate              # integrate deg/s -> degrees
        print(f"  done: net rotation {rotated:+.1f} deg "
              f"(peak rate {max(turn, key=abs):+.1f} deg/s)")
        if abs(rotated) < 15:
            print("  TOO SMALL to judge -- the car barely moved. Run it again")
            print("  and turn at least a quarter turn.")
        elif rotated > 0:
            print("  POSITIVE for a left turn -> ODOM_GYRO_SIGN = 1.0 is correct.")
        else:
            print("  NEGATIVE for a left turn -> the gyro is inverted.")
            print("  Set ODOM_GYRO_SIGN = -1.0 (consistent with the board")
            print("  reading roll ~180 deg, i.e. mounted upside down).")
        return

    # Driving: how much filtering does this chassis actually need?
    print(f"\n  current filter: DRIVE_YAW_SMOOTHING = {config.DRIVE_YAW_SMOOTHING}"
          f"  (lag ~{1.0 / (config.DRIVE_YAW_SMOOTHING * rate) * 1000:.0f} ms)")
    print("\n  alpha   residual sd   lag      verdict")
    for alpha in (1.0, 0.5, 0.3, 0.15, 0.08):
        residual = statistics.pstdev(ema(samples, alpha))
        lag_ms = 1.0 / (alpha * rate) * 1000
        note = "unfiltered" if alpha == 1.0 else ""
        if alpha == config.DRIVE_YAW_SMOOTHING:
            note = "<- current"
        print(f"   {alpha:4.2f}    {residual:7.3f}      {lag_ms:5.0f} ms  {note}")
    print("\n  Pick the LARGEST alpha (least lag) whose residual sd is still")
    print("  well under the drift you need to correct -- a few tenths deg/s.")


if __name__ == "__main__":
    main()
