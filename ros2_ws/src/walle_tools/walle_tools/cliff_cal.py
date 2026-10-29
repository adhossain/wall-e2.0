"""Calibrate the Sharp GP2Y0A21 cliff sensor threshold.

The threshold is only valid for one beam path, and the sensor was moved for
the ROS2 build. This samples /cliff/state over every floor surface the
robot will drive on and over a real edge, then puts the threshold 60% of
the way up from the worst edge reading to the worst floor reading --
biased toward the floor because a missed cliff is unrecoverable and a false
one merely annoying.

    ros2 run walle_tools cliff_cal          (with the robot stack running)

Reads the running power node's topic, so unlike the old tool there is no
need to stop anything: the ADC is only ever driven by one process. Charge
the battery first -- below ~7 V the Sharp's reading sags with the 5 V rail.
"""

from __future__ import annotations

import math
import statistics
import sys

from walle_interfaces.msg import CliffState
from walle_hardware import calibration

from .common import ask, finish, start

SAMPLE_S = 1.0


def burst(node, label: str) -> list[float]:
    samples = [m.voltage for m in node.record("/cliff/state", SAMPLE_S)
               if math.isfinite(m.voltage)]
    if not samples:
        print("  no readings -- is the power node running?")
        return []
    print(f"  {label}: {len(samples)} samples, min {min(samples):.3f} V, "
          f"mean {statistics.fmean(samples):.3f} V, max {max(samples):.3f} V")
    return samples


def main() -> None:
    print(__doc__.split("\n\n")[1])
    node = start("cliff_cal")
    node.watch("/cliff/state", CliffState)
    first = node.wait_for("/cliff/state")
    if first is None:
        finish(node)
        sys.exit("  no /cliff/state -- start the robot stack first")
    if first.bypassed:
        print(f"  WARNING: guard bypassed, battery {first.battery_voltage:.2f} V -- "
              "readings on a flat pack are not trustworthy")
    print(f"  current threshold {first.threshold:.3f} V\n")

    floors: list[float] = []
    while True:
        name = ask("  Put the car on a FLOOR surface and type its name (blank when done): ")
        if not name:
            break
        floors += burst(node, name)
    edges: list[float] = []
    while True:
        name = ask("  Hold the sensor over an EDGE / drop and type a label (blank when done): ")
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
    print(f"  floors peaked at {max(floors):.3f} V; cliff.max_plausible_v must stay above "
          "that (and above the reading with the motors running)")
    if ask("\n  Save it? [y/N] ").lower() == "y":
        path = calibration.update("cliff", {"threshold_v": threshold})
        print(f"  saved to {path}\n  restart to use it:  sudo systemctl restart walle")


if __name__ == "__main__":
    main()
