#!/usr/bin/env python3
"""RaspTank2 -- measure the lidar's per-bearing self mask.

The robot's own mast, camera and wiring sit in the scan plane, at different
distances in different directions. A single LIDAR_SELF_M cutoff cannot fit
that: set it small and the robot reads itself as an obstacle and refuses to
move; set it large and whole sectors go blind, which made obstacle
avoidance steer into a wall rather than the gap beside it.

This records the furthest the robot's own structure reaches at each
bearing, adds a margin, and saves the result to calibration.json.

    # with the firmware RUNNING (this reads its telemetry)
    ~/rasptank2-trixie/.venv/bin/python ~/rasptank2-trixie/tools/lidar_mask.py

PUT THE CAR IN CLEAR SPACE FIRST -- nothing within SEARCH_M of it in any
direction, including the floor in front of a wall. Anything closer than
that is recorded as part of the robot and masked out permanently.

Move the camera gimbal through its full range while this runs, or park it
where it normally sits: whatever the camera can swing into, the mask has to
cover, or the problem comes back when it next moves.
"""

import argparse
import json
import math
import ssl
import sys
import time
import urllib.request
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from rasptank import config  # noqa: E402

URL = "https://localhost:5000/api/lidar/scan"
CTX = ssl._create_unverified_context()
SEARCH_M = 0.50            # returns beyond this are the room, not the robot


def fetch() -> dict | None:
    try:
        with urllib.request.urlopen(URL, context=CTX, timeout=3) as response:
            return json.load(response)
    except Exception as exc:
        print(f"  cannot read the lidar: {exc}")
        return None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--seconds", type=float, default=20.0)
    parser.add_argument("--dry-run", action="store_true",
                        help="print the mask without saving it")
    args = parser.parse_args()

    step = config.LIDAR_MASK_STEP_DEG
    buckets = int(round(360 / step))
    reach = [0.0] * buckets

    print(__doc__.split("\n\n")[2].strip())
    if input("\n  Is the car in clear space? type yes: ").strip().lower() != "yes":
        sys.exit("aborted")

    first = fetch()
    if first is None:
        sys.exit("  is the firmware running?")
    offset = first.get("offset", 0.0)

    print(f"\n  sampling for {args.seconds:.0f} s -- move the gimbal through "
          "its range now ...")
    deadline = time.time() + args.seconds
    scans = 0
    while time.time() < deadline:
        data = fetch()
        if data is None:
            break
        scans += 1
        for angle, mm, _quality in data["points"]:
            metres = mm / 1000.0
            if metres <= 0.0 or metres > SEARCH_M:
                continue
            bearing = (-(angle - offset) + 180.0) % 360.0 - 180.0
            index = int((bearing + 180.0) // step) % buckets
            reach[index] = max(reach[index], metres)
        time.sleep(0.1)

    margin = config.LIDAR_MASK_MARGIN_M
    mask = [round(r + margin, 3) if r else round(config.LIDAR_SELF_M, 3)
            for r in reach]

    print(f"\n  {scans} scans. Mask, by bearing (+ is left, 0 is ahead):")
    for index in range(buckets):
        bearing = -180 + index * step
        if -90 <= bearing <= 90:        # the half that matters for driving
            bar = "#" * int(mask[index] * 100)
            seen = "measured" if reach[index] else "no returns, default"
            print(f"   {bearing:+4d} deg : {mask[index]:.3f} m  {bar} ({seen})")

    worst = max(mask)
    print(f"\n  largest radius {worst:.3f} m at "
          f"{-180 + mask.index(worst) * step:+d} deg")
    if worst > SEARCH_M - 0.05:
        print("  WARNING: that is close to the search limit -- something in the")
        print("  room may have been recorded as part of the robot. Re-run with")
        print("  more space around the car.")

    if args.dry_run:
        print("\n  dry run, nothing saved")
        return

    data = config.read_calibration()
    data["lidar_mask"] = {"step_deg": step, "radii_m": mask}
    config.save_calibration(data)
    print(f"\n  saved to {config.CALIBRATION_FILE}")
    print("  restart the firmware to use it:  sudo systemctl restart rasptank")


if __name__ == "__main__":
    main()
