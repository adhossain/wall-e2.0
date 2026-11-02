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


def nudge_room_cm(remaining_cm: float, speed: float, brake_cm: float,
                  margin_cm: float) -> float:
    """Room a nudge needs: what is left of it, the brake slide at this speed
    (it scales with speed squared, 9 cm at full throttle), and a margin."""
    fraction = min(1.0, abs(speed) / 100.0)
    return max(0.0, remaining_cm) + brake_cm * fraction * fraction + margin_cm


def path_clearance_m(points, forward: bool, angle_deg: float, wheelbase_m: float,
                     lidar_x_m: float, front_x_m: float, rear_x_m: float,
                     half_width_m: float, lookahead_m: float, step_m: float = 0.01):
    """How far the car can travel on its current path before its body
    reaches a lidar return, or None if nothing is in the way within
    lookahead_m.

    The body is swept along the real path -- straight, or the arc the
    steering angle makes about the rear axle -- rather than taking the
    nearest return in a wedge. A wedge wide enough to cover a turn also
    takes in things beside the car: a cabinet 16 cm off the side read as an
    obstacle 3 cm ahead AND behind, and the car could go nowhere.

    points: [(bearing_deg, range_m)] about the lidar, + = left (robot_points).
    Frame: base_link -- rear axle centre, x forward, y left. front_x_m and
    rear_x_m are the body's outermost ends (rear_x_m negative behind the
    axle); half_width_m includes any side margin wanted. Returns already
    inside the footprint are the robot itself and are ignored.
    """
    import numpy as np

    if not points:
        return None
    pts = np.asarray(points, dtype=float)
    bearing = np.radians(pts[:, 0])
    px = lidar_x_m + pts[:, 1] * np.cos(bearing)
    py = pts[:, 1] * np.sin(bearing)

    def inside(x, y):
        return (x >= rear_x_m) & (x <= front_x_m) & (np.abs(y) <= half_width_m)

    keep = ~inside(px, py)
    reach = lookahead_m + math.hypot(max(front_x_m, -rear_x_m), half_width_m)
    keep &= np.hypot(px, py) <= reach
    px, py = px[keep], py[keep]
    if px.size == 0:
        return None

    s = np.arange(step_m, lookahead_m + step_m / 2, step_m) * (1.0 if forward else -1.0)
    if abs(angle_deg) < 0.5 or not wheelbase_m:
        heading = np.zeros_like(s)
        ox, oy = s, np.zeros_like(s)
    else:
        radius = wheelbase_m / math.tan(math.radians(abs(angle_deg)))
        side = 1.0 if angle_deg > 0 else -1.0          # turn centre on the left for + angles
        heading = side * s / radius
        ox = radius * np.sin(np.abs(heading)) * np.sign(s)
        oy = side * radius * (1.0 - np.cos(heading))
    # Every return in the car's frame at every pose along the path: K x N.
    dx = px[None, :] - ox[:, None]
    dy = py[None, :] - oy[:, None]
    c, sn = np.cos(heading)[:, None], np.sin(heading)[:, None]
    lx = dx * c + dy * sn
    ly = -dx * sn + dy * c
    hit = inside(lx, ly).any(axis=1)
    if not hit.any():
        return None
    return float(abs(s[int(np.argmax(hit))]) - step_m)
