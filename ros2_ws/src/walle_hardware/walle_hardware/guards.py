"""
Collision-guard arithmetic, kept free of ROS so it can be tested.

The threshold is not a fixed distance: it is the minimum gap plus the
distance the car travels between a sensor reading and coming to rest at
this speed. A fixed 5 cm at full speed would mean hitting the wall.
"""

from __future__ import annotations

import math


def stopping_cm(speed: float, top_speed_cms: float, brake_cm: float,
                latency_s: float) -> float:
    """How far the car travels between a sensor reading and standing still.

    Two parts: the distance covered during one sensor cycle at this speed,
    then the brake slide, which scales roughly with the square of speed.
    Measured 2026-10-27, full throttle on a charged pack: 69.9 cm/s top,
    9.0 cm brake slide.
    """
    fraction = min(1.0, abs(speed) / 100.0)
    velocity = top_speed_cms * fraction
    return velocity * latency_s + brake_cm * fraction * fraction


def sector_half_width(base_half_deg: float, angle_deg: float, wheelbase_m: float,
                      stop_m: float) -> float:
    """Lidar guard sector half-width, widened by the heading swing the car
    makes before it can stop.

    Widening (rather than swinging the sector to one side) looks at both
    sides of the arc, so it errs toward stopping early; swinging could point
    the sector past something dead ahead. The front sonar cannot do this --
    at lock the car curves out of its beam within ~0.5 m (T-093n).
    """
    swing = 0.0
    if angle_deg and wheelbase_m:
        radius = wheelbase_m / math.tan(math.radians(abs(angle_deg)))
        if radius:
            swing = math.degrees(stop_m / radius)
    return min(90.0, base_half_deg + abs(swing))
