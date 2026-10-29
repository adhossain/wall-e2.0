#!/usr/bin/env python3
"""RaspTank2 -- open-loop straight drift (T-093h) -> DRIVE_STEER_TRIM_DEG.

Drives straight with the heading loop OFF and measures how much the car
curves, using the gyro for rotation and the encoders for distance. Reports
drift in degrees per metre and the steering angle that cancels it.

That angle is the seed the yaw loop starts from. Without it the loop has to
discover the standing offset every run -- on the tank it took ~2.5 s to wind
out to it, most of a short run, with the robot drifting the whole time.

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/drift_cal.py

Needs 2-3 m of clear floor. Guards are bypassed, so nothing stops the car
but the run timer and you. Wheels are held at the calibrated centre.

Run it at the speed you actually drive at: drift is not the same at every
speed, and the trim is a single number.
"""

import argparse
import math
import statistics
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

from rasptank import config  # noqa: E402
from rasptank.hal import (drive as drive_module, encoders, imu as imu_module,  # noqa: E402
                          motors, pca9685, steering)

RUN_LIMIT_S = 5.0
LAUNCH_S = 0.4              # the window the launch kick happens in


def one_run(enc, sensor, speed: float, seconds: float,
            closed: bool = False) -> tuple[float, float, float]:
    """Returns (launch degrees, steady degrees, metres) for one straight run.

    Split because they are different faults with different fixes. A standing
    curvature is what DRIVE_STEER_TRIM_DEG cancels. A kick in the first
    fraction of a second -- one wheel gripping before the other -- is a
    heading offset the car then carries in a straight line, and no steering
    trim removes it. Skipping the launch window hid a measured 6 cm of
    lateral offset behind a gyro reading of 0.3 deg.
    """
    steering.set_angle(0.0)                 # calibrated centre, not raw 1500
    time.sleep(0.3)
    enc.reset()
    rate = config.DRIVE_SAMPLE_HZ
    period = 1.0 / rate
    if closed:
        drive_module.device().go(speed)     # through the heading loop
    else:
        motors._output(speed, speed)        # straight to the H-bridges

    launch = steady = 0.0
    started = time.monotonic()
    deadline = started + LAUNCH_S + seconds
    while time.monotonic() < deadline:
        degrees = sensor.gyro[2] * period    # deg/s * s, sign already applied
        if time.monotonic() - started < LAUNCH_S:
            launch += degrees
        else:
            steady += degrees
        time.sleep(period)
    travelled = sum(enc.distance()) / 2.0

    if closed:
        drive_module.device().stop()
    motors._output(0.0, 0.0)
    time.sleep(0.4)
    motors.coast()
    return launch, steady, travelled


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--speed", type=float, default=60.0)
    parser.add_argument("--seconds", type=float, default=2.5)
    parser.add_argument("--runs", type=int, default=3)
    parser.add_argument("--closed", action="store_true",
                        help="drive through the heading loop, to compare against open loop")
    args = parser.parse_args()
    seconds = min(args.seconds, RUN_LIMIT_S)

    if args.closed:
        # The loop writes through motors.steer(), which is guarded. With the
        # firmware stopped the cliff and sonar threads start cold and refuse
        # everything until they have read once, so neutralise them here --
        # the tool already warns that nothing will stop the car but you.
        motors._cliff_blocks = lambda speed: False
        motors._collision_blocks = lambda speed: (False, "")
        drive_module.device().enabled = True
    elif config.DRIVE_CLOSED_LOOP:
        sys.exit("DRIVE_CLOSED_LOOP is True -- without --closed this measures "
                 "the OPEN loop. Set it False in config.py, or pass --closed.")

    pca9685.device()
    enc = encoders.device()
    sensor = imu_module.imu()
    if not enc.available:
        sys.exit(f"encoders unavailable: {enc.blocked or ''}")
    if not sensor.available:
        sys.exit("IMU unavailable -- is the firmware still running?")

    mode = "CLOSED loop (kp %.2f ki %.2f)" % (config.DRIVE_STEER_KP, config.DRIVE_STEER_KI) \
        if args.closed else "OPEN loop"
    print(f"\n  {args.runs} runs, speed {args.speed:.0f}, {seconds:.1f} s each, {mode}.")
    print("  2-3 m of clear floor, wheels straight. NO GUARDS ARE ACTIVE.")
    print(f"  Gyro sign is {config.IMU_GYRO_SIGN:+.0f}; positive drift = curving LEFT.")

    drifts, launches = [], []
    try:
        for n in range(1, args.runs + 1):
            if input(f"\n  run {n}/{args.runs} -- type go: ").strip().lower() != "go":
                break
            launch, steady, travelled = one_run(enc, sensor, args.speed, seconds,
                                                closed=args.closed)
            if travelled < 0.2:
                print(f"    only {travelled:.2f} m -- did it move? discarded")
                continue
            per_m = steady / travelled
            drifts.append(per_m)
            launches.append(launch)
            total = launch + steady
            # Where a run ends is the launch offset carried along, plus the
            # arc from the steady curvature: L*sin(launch) + L*steady/2.
            offset_cm = (travelled * math.sin(math.radians(launch))
                         + travelled * math.radians(steady) / 2.0) * 100
            print(f"    launch {launch:+5.1f} deg | steady {steady:+5.1f} deg "
                  f"over {travelled:.2f} m ({per_m:+.2f} deg/m)")
            print(f"      -> predicts {offset_cm:+5.1f} cm sideways "
                  f"({'left' if offset_cm > 0 else 'right'}) at the end")
    except KeyboardInterrupt:
        print("\n  aborted")
    finally:
        try:
            motors._output(0.0, 0.0)
            time.sleep(0.2)
            motors.coast()
        except Exception:
            pass

    if not drifts:
        return
    drift = statistics.fmean(drifts)
    # Curvature: a steering angle a gives 1/R = tan(a)/wheelbase, and the car
    # turns (180/pi)/R degrees per metre. Invert that for the angle that
    # cancels the measured drift, and negate it to steer the other way.
    radians_per_m = math.radians(drift)
    trim = -math.degrees(math.atan(config.ACKERMANN_WHEELBASE_M * radians_per_m))

    launch_mean = statistics.fmean(launches)
    print(f"\n{'=' * 60}")
    print(f"  launch kick  {launch_mean:+.1f} deg mean "
          f"(spread {max(launches) - min(launches):.1f})")
    print(f"  steady drift {drift:+.2f} deg/m (spread {max(drifts) - min(drifts):.2f})")
    if abs(launch_mean) > 1.0:
        print("  The launch kick dominates. A steering trim CANNOT fix that --")
        print("  it is one wheel gripping before the other. Look at tyre grip,")
        print("  a sticky gearbox, or the motors starting at different duties.")
    print(f"  DRIVE_STEER_TRIM_DEG = {trim:+.2f}      (now {config.DRIVE_STEER_TRIM_DEG})")
    print(f"  i.e. hold {abs(trim):.2f} deg of "
          f"{'left' if trim > 0 else 'right'} steering to run straight")
    if abs(drift) < 0.5:
        print("  That is small -- the car tracks nearly straight already.")
    print(f"{'=' * 60}")


if __name__ == "__main__":
    main()
