"""Measure the lidar's per-bearing self mask.

The robot's own mast, camera and wiring sit in the scan plane at different
distances in different directions, so one cutoff radius cannot fit. This
records the furthest the robot's structure reaches at each bearing, adds a
margin, and saves it to calibration.json, where scan_filter picks it up.

    ros2 run walle_tools lidar_mask         (with the robot stack running)

PUT THE CAR IN CLEAR SPACE FIRST -- nothing within 0.5 m of it in any
direction. Anything closer is recorded as part of the robot and masked out.

Sweep the camera gimbal through its full range while this runs (arrow
keys / I J K L in the web UI): whatever the camera can swing into, the mask
has to cover, or the problem comes back when it next moves.
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from walle_hardware import calibration
from walle_hardware.scan_geometry import robot_points

from .common import ask, finish, start

SEARCH_M = 0.50       # returns beyond this are the room, not the robot


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--step", type=float, default=5.0, help="bucket width, degrees")
    parser.add_argument("--margin", type=float, default=0.03, help="added to every bucket, m")
    parser.add_argument("--fallback", type=float, default=0.22,
                        help="radius for buckets with no returns, m")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    print(__doc__.split("\n\n")[3])
    if ask("\n  Is the car in clear space? type yes: ").lower() != "yes":
        sys.exit("aborted")

    node = start("lidar_mask")
    tf = Buffer()
    TransformListener(tf, node)
    node.watch("/scan", LaserScan)
    if node.wait_for("/scan") is None:
        finish(node)
        sys.exit("  no /scan -- is the robot stack running and the lidar up?")
    yaw = 0.0
    for _ in range(30):
        try:
            frame = node.latest["/scan"].header.frame_id
            yaw = tf.lookup_transform("base_link", frame, Time()).transform.rotation
            yaw = math.atan2(2 * (yaw.w * yaw.z + yaw.x * yaw.y), 1 - 2 * (yaw.y ** 2 + yaw.z ** 2))
            break
        except Exception:
            time.sleep(0.1)
    else:
        print("  WARNING: no base_link -> laser transform; assuming the lidar faces forward")
        yaw = 0.0

    buckets = int(round(360 / args.step))
    reach = [0.0] * buckets
    print(f"\n  sampling for {args.seconds:.0f} s -- sweep the gimbal now ...")
    scans = node.record("/scan", args.seconds)
    for scan in scans:
        for bearing, r in robot_points(scan, yaw):
            if r <= SEARCH_M:
                index = int((bearing + 180.0) // args.step) % buckets
                reach[index] = max(reach[index], r)
    finish(node)

    mask = [round(r + args.margin, 3) if r else round(args.fallback, 3) for r in reach]
    print(f"\n  {len(scans)} scans. Mask by bearing (+ is left, 0 is ahead):")
    for index in range(buckets):
        bearing = -180 + index * args.step
        if -90 <= bearing <= 90:
            seen = "measured" if reach[index] else "no returns, default"
            print(f"   {bearing:+5.0f} deg : {mask[index]:.3f} m  "
                  f"{'#' * int(mask[index] * 100)} ({seen})")
    worst = max(mask)
    print(f"\n  largest radius {worst:.3f} m at {-180 + mask.index(worst) * args.step:+.0f} deg")
    if worst > SEARCH_M - 0.05:
        print("  WARNING: close to the search limit -- something in the room may have been")
        print("  recorded as part of the robot. Re-run with more space around the car.")
    if args.dry_run:
        print("\n  dry run, nothing saved")
        return
    path = calibration.update("lidar_mask", {"step_deg": args.step, "radii_m": mask})
    print(f"\n  saved to {path}\n  restart to use it:  sudo systemctl restart walle")


if __name__ == "__main__":
    main()
