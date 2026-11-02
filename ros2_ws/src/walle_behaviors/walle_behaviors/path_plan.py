"""
Pick a steering angle by testing paths, not by looking for a gap.

Each candidate (a fraction of the usable lock) is swept along its real path
with the same check the base node's lidar guard applies, so a path chosen
here is one the guard will let the car drive. The gentlest steering that is
clear for long enough wins: a wall ahead with room just to the left gets a
small correction, not full lock and a three-point turn.
"""

from __future__ import annotations

from walle_hardware.guards import path_clearance_m

CANDIDATES = (0.0, 0.2, -0.2, 0.4, -0.4, 0.6, -0.6, 0.8, -0.8, 1.0, -1.0)


def fraction_to_angle(fraction: float, lock_deg) -> float:
    """lock_deg is (right, left) as the base node reports it: right negative."""
    right, left = lock_deg
    return fraction * (left if fraction >= 0 else -right)


def clearances(points, forward: bool, geometry: dict, lookahead_m: float,
               candidates=CANDIDATES) -> list[tuple[float, float]]:
    """[(fraction, clear_cm)] for each candidate; clear_cm is capped at the lookahead."""
    out = []
    for fraction in candidates:
        travel = path_clearance_m(
            points, forward, fraction_to_angle(fraction, geometry["lock_deg"]),
            geometry["wheelbase_m"], geometry["lidar_x_m"],
            front_x_m=geometry["front_x_m"], rear_x_m=geometry["rear_x_m"],
            half_width_m=geometry["half_width_m"], lookahead_m=lookahead_m)
        out.append((fraction, lookahead_m * 100.0 if travel is None else travel * 100.0))
    return out


def gentlest(table, need_cm: float, prefer_side: int = 0, min_angle_deg: float = 0.0,
             lock_deg=(-1.0, 1.0), tie_deg: float = 3.0) -> tuple[float, float] | None:
    """(fraction, clear_cm) of the smallest steering clear for need_cm, or None.

    Ranked by the real steering angle: the locks are asymmetric (about 21
    deg left, 27 right), so equal fractions are not equal turns. Angles
    within tie_deg count as equal and prefer_side (+1 left, -1 right) decides,
    so the car does not dither between two near-equal gaps. min_angle_deg
    rules out near-straight paths -- used when the sonar sees something low
    straight ahead that the lidar, up at 20 cm, cannot.
    """
    good = []
    for fraction, clear in table:
        if clear < need_cm:
            continue
        angle = abs(fraction_to_angle(fraction, lock_deg))
        if angle < min_angle_deg:
            continue
        good.append((fraction, clear, angle))
    if not good:
        return None
    best = min(good, key=lambda item: (round(item[2] / tie_deg),
                                       0 if prefer_side and item[0] * prefer_side > 0 else 1,
                                       item[2], -item[1]))
    return best[0], best[1]
