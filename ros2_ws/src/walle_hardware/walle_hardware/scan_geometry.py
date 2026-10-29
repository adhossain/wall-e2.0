"""
LaserScan helpers shared by the base node's lidar guard, the scan filter
and the behaviours.

Robot bearings are degrees, counter-clockwise, 0 straight ahead, -180..180
(the ROS convention). A LaserScan is in the laser frame; its yaw in
base_link comes from TF, so the forward offset is measured once (in the
URDF) and every consumer agrees.

Ranges are measured from the LIDAR, not from the robot's centre or bumper.
That is what the self mask was measured in, and the guard subtracts the
lidar-to-bumper overhang itself.
"""

from __future__ import annotations

import math


def wrap180(degrees: float) -> float:
    return (degrees + 180.0) % 360.0 - 180.0


def robot_points(scan, laser_yaw_rad: float = 0.0) -> list[tuple[float, float]]:
    """[(bearing_deg, range_m), ...] for every valid return in a LaserScan.

    NaN (masked or invalid) and +inf (no return) are skipped, as is
    anything outside the scan's own range_min..range_max.
    """
    out = []
    angle = scan.angle_min + laser_yaw_rad
    step = scan.angle_increment
    low, high = scan.range_min, scan.range_max
    for r in scan.ranges:
        if math.isfinite(r) and low <= r <= high:
            out.append((wrap180(math.degrees(angle)), r))
        angle += step
    return out


def nearest_in_sector(points, centre_deg: float, half_width_deg: float) -> float | None:
    """Nearest range within a bearing window, or None if nothing is there.

    None means "nothing in range in that sector". Callers that must tell
    "not looking" apart from "clear" check the scan's freshness first.
    """
    best = None
    for bearing, r in points:
        if abs(wrap180(bearing - centre_deg)) <= half_width_deg and (best is None or r < best):
            best = r
    return best


class SelfMask:
    """How far the robot's own mast, camera and wiring reach at each bearing.

    A single radius is the wrong shape for this robot: its structure
    reaches 7 cm at some bearings and 22 cm at others. Set one number small
    and the robot reads itself as an obstacle and refuses to move; set it
    large and whole sectors go blind -- which made obstacle avoidance steer
    into a wall rather than the gap beside it.

    radii are per bucket of step_deg, starting at -180 robot bearing.
    Without a measured mask every bearing uses the fallback radius.
    """

    def __init__(self, fallback_m: float, step_deg: float = 5.0,
                 radii: list[float] | None = None) -> None:
        self.fallback_m = float(fallback_m)
        self.step_deg = float(step_deg)
        self.radii = None
        if radii and step_deg and abs(len(radii) * step_deg - 360.0) < 1e-6:
            self.radii = [float(r) for r in radii]

    @property
    def measured(self) -> bool:
        return self.radii is not None

    def radius(self, bearing_deg: float) -> float:
        if not self.radii:
            return self.fallback_m
        index = int((wrap180(bearing_deg) + 180.0) // self.step_deg)
        return self.radii[index % len(self.radii)]
