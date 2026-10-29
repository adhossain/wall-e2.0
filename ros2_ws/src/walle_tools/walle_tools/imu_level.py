"""IMU mounting check and level offsets.

Two traps from the old build, checked in one pass:

1. Yaw sign. The board was mounted upside down and a LEFT turn integrated
   NEGATIVE. A heading loop fed an inverted rate becomes positive feedback.
   You turn the car left by hand; this says whether /imu/data agrees.
2. Level offsets: what pitch and roll read on a flat floor, subtracted so
   level reads zero (the map recorder's tilt check depends on it).

    ros2 run walle_tools imu_level          (with the robot stack running)
"""

from __future__ import annotations

import math
import statistics
import sys

from sensor_msgs.msg import Imu

from walle_hardware import calibration

from .common import ask, finish, start


def main() -> None:
    node = start("imu_level")
    node.watch("/imu/data", Imu)
    node.watch_status("imu")
    if node.wait_for("/imu/status") is None or node.wait_for("/imu/data") is None:
        finish(node)
        sys.exit("  no IMU data -- is the robot stack running?")

    ask("\n  1/2  Put the car on a FLAT floor, hands off, then press Enter.")
    statuses = node.record("/imu/status", 4.0)
    pitches = [s["raw_pitch"] for s in statuses]
    rolls = [s["raw_roll"] for s in statuses]
    pitch, roll = statistics.fmean(pitches), statistics.fmean(rolls)
    print(f"  level reads pitch {pitch:+.2f}, roll {roll:+.2f} deg "
          f"(spread {max(pitches) - min(pitches):.2f} / {max(rolls) - min(rolls):.2f})")
    if abs(roll) > 90:
        print("  WARNING: roll is near 180 -- mount_rpy_deg does not match how the board is")
        print("  fitted. Flip the roll entry in walle.yaml (180 <-> 0) and run this again.")

    ask("\n  2/2  Press Enter, then turn the car about a quarter turn LEFT by hand (6 s).")
    samples = node.record("/imu/data", 6.0)
    finish(node)
    yaw = 0.0
    for previous, current in zip(samples, samples[1:]):
        dt = (current.header.stamp.sec - previous.header.stamp.sec
              + (current.header.stamp.nanosec - previous.header.stamp.nanosec) / 1e9)
        yaw += current.angular_velocity.z * max(0.0, min(0.2, dt))
    degrees = math.degrees(yaw)
    print(f"  integrated {degrees:+.1f} deg")
    if degrees > 30:
        print("  OK: a left turn reads positive.")
    elif degrees < -30:
        print("  WRONG SIGN: a left turn reads negative. Change mount_rpy_deg in walle.yaml")
        print("  (180 <-> 0 roll) BEFORE trusting odometry or enabling heading hold.")
    else:
        print("  inconclusive -- turn further, or check the IMU node is publishing.")

    if ask("\n  Save the level offsets? [y/N] ").lower() == "y":
        path = calibration.update("imu", {"pitch_offset_deg": round(pitch, 2),
                                          "roll_offset_deg": round(roll, 2)})
        print(f"  saved to {path}\n  restart to use it:  sudo systemctl restart walle")


if __name__ == "__main__":
    main()
