"""Calibrate the Sharp GP2Y0A21 cliff sensor threshold.

The threshold is only valid for one beam path, and the sensor was moved for
the ROS2 build. This samples /cliff/state over every floor surface the
robot will drive on and over a real edge, then puts the threshold 60% of
the way up from the worst edge reading to the worst floor reading --
biased toward the floor because a missed cliff is unrecoverable and a false
one merely annoying.

    ros2 run walle_tools cliff_cal          (with the robot stack running)
    ros2 run walle_tools cliff_cal --rear   the rear cliff sensor (fw 8, saved as cliff_rear)

Reads the running power node's topic, so unlike the old tool there is no
need to stop anything: the ADC is only ever driven by one process. Charge
the battery first -- below ~7 V the Sharp's reading sags with the 5 V rail.
"""

from __future__ import annotations

import math
import statistics
import sys

from std_msgs.msg import Float32

from walle_interfaces.msg import CliffState
from walle_hardware import calibration

from .common import ask, finish, start

SAMPLE_S = 1.0


REAR = "--rear" in sys.argv          # the rear cliff sensor (ADS A1, fw 8)
RAW = "/cliff/rear/raw" if REAR else "/cliff/raw"
STATE = "/cliff/rear/state" if REAR else "/cliff/state"
KEY = "cliff_rear" if REAR else "cliff"


def burst(node, label: str) -> list[float]:
    samples = [m.data for m in node.record(RAW, SAMPLE_S) if math.isfinite(m.data)]
    if not samples:
        print("  no readings -- is the power node running?")
        return []
    print(f"  {label}: {len(samples)} samples, min {min(samples):.3f} V, "
          f"mean {statistics.fmean(samples):.3f} V, max {max(samples):.3f} V")
    return samples


def main() -> None:
    print(__doc__.split("\n\n")[1])
    node = start("cliff_cal")
    print(f"  calibrating the {'REAR' if REAR else 'FRONT'} cliff sensor ({RAW})")
    node.watch(STATE, CliffState)
    node.watch(RAW, Float32)
    first = node.wait_for(STATE, 2.0) or node.wait_for(RAW)
    if node.wait_for(RAW) is None:
        finish(node)
        sys.exit(f"  no {RAW} -- start the robot stack first")
    if isinstance(first, CliffState) and first.bypassed:
        print(f"  WARNING: guard bypassed, battery {first.battery_voltage:.2f} V -- "
              "readings on a flat pack are not trustworthy")

    floors: list[float] = []
    while True:
        name = ask("  Put the car on a FLOOR surface and type its name (blank when done): ")
        if not name:
            break
        floors += burst(node, name)
    edges: list[float] = []
    while True:
        name = ask(f"  Hold the {'rear' if REAR else 'front'} sensor over an EDGE / drop and type a label (blank when done): ")
        if not name:
            break
        edges += burst(node, name)
    finish(node)

    if not floors or not edges:
        sys.exit("  need at least one floor and one edge measurement")
    floor_low, edge_high = min(floors), max(edges)
    separation = floor_low - edge_high
    print(f"\n  worst floor {floor_low:.3f} V, worst edge {edge_high:.3f} V, "
          f"separation {separation:.3f} V")
    if separation <= 0.1:
        sys.exit("  floor and edge overlap -- re-aim the sensor (steeper or higher), then retry")
    threshold = round(edge_high + 0.6 * separation, 3)
    print(f"  suggested threshold {threshold:.3f} V "
          f"({threshold - edge_high:.2f} V above the edge, {floor_low - threshold:.2f} V "
          "below the floor)")
    # Motor PWM on the shared 5 V rail lifted the floor reading ~0.16 V on
    # the old mount; 0.35 V of headroom covers that with margin.
    ceiling = round(min(4.0, max(floors) + 0.35), 2)    # ADS1115 full scale is 4.096 V
    print(f"  spike ceiling {ceiling:.2f} V (highest floor {max(floors):.3f} V + 0.35). "
          "Re-check with the wheels turning: if spikes climb, raise it.")
    if ask("\n  Save it? [y/N] ").lower() == "y":
        path = calibration.update(KEY, {"threshold_v": threshold, "max_plausible_v": ceiling})
        print(f"  saved to {path}\n  restart to use it:  sudo systemctl restart walle")


if __name__ == "__main__":
    main()
