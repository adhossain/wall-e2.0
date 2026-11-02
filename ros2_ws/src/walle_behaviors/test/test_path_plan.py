import math

from walle_behaviors.path_plan import clearances, fraction_to_angle, gentlest

G = dict(lock_deg=[-26.7, 21.1], wheelbase_m=0.16, lidar_x_m=0.115, front_x_m=0.215,
         rear_x_m=-0.045, half_width_m=0.11)
LOOK = 0.6


def _at(x, y):
    dx = x - G["lidar_x_m"]
    return (math.degrees(math.atan2(y, dx)), math.hypot(dx, y))


def _wall(x, y_from, y_to):
    return [_at(x, y_from + i * 0.01) for i in range(int(round((y_to - y_from) / 0.01)) + 1)]


def test_open_floor_drives_straight():
    assert gentlest(clearances([], True, G, LOOK), 35.0, lock_deg=G["lock_deg"]) == (0.0, 60.0)


def test_wall_ahead_with_room_left_takes_a_partial_left_turn():
    pts = _wall(0.70, -0.60, 0.05)               # blocks straight on, open to the left
    table = clearances(pts, True, G, LOOK)
    straight = dict(table)[0.0]
    assert straight < 60.0
    choice = gentlest(table, need_cm=55.0, lock_deg=G["lock_deg"])
    assert choice is not None and 0.0 < choice[0] < 1.0
    # nothing gentler on the left would also have done
    assert all(c < 55.0 for f, c in table if 0.0 <= f < choice[0])


def test_sonar_cone_rules_out_near_straight():
    table = clearances([], True, G, LOOK)
    choice = gentlest(table, 35.0, min_angle_deg=10.0, lock_deg=G["lock_deg"])
    assert abs(fraction_to_angle(choice[0], G["lock_deg"])) >= 10.0


def test_preferred_side_breaks_ties():
    table = clearances([], True, G, LOOK)
    assert gentlest(table, 35.0, prefer_side=-1, min_angle_deg=10.0, lock_deg=G["lock_deg"])[0] < 0
    assert gentlest(table, 35.0, prefer_side=+1, min_angle_deg=10.0, lock_deg=G["lock_deg"])[0] > 0


def test_boxed_in_has_no_forward_path():
    box = _wall(0.30, -0.5, 0.5) + [_at(x / 100, 0.15) for x in range(-10, 30)] \
        + [_at(x / 100, -0.15) for x in range(-10, 30)]
    assert gentlest(clearances(box, True, G, LOOK), 35.0) is None
