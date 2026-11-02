"""Offline checks of the logic ported from the old firmware. No hardware."""

import math
from types import SimpleNamespace

import numpy as np
import pytest

from walle_hardware import guards, scan_geometry
from walle_hardware import steering as geo
from walle_hardware.base_node import _apply_trim, _scale
from walle_hardware.drivers import ws2812
from walle_hardware.drivers.ir_decoder import IrDecoder
from walle_hardware.drivers.pca9685 import prescale_for
from walle_hardware.drivers.quadrature import Wheel
from walle_hardware.drivers.rplidar_c1 import SampleParser, parse_sample
from walle_hardware.imu_node import rotation

CFG = geo.SteeringConfig()


# -- steering -------------------------------------------------------------------
def test_pulse_interpolates_each_side_separately():
    assert geo.pulse_us(CFG, 0.0) == CFG.center_us
    # Inside the margin the angle is clamped, so test the slope instead.
    left = geo.pulse_us(CFG, 10.0)
    right = geo.pulse_us(CFG, -10.0)
    assert left == pytest.approx(CFG.center_us + (2000 - 1610) * 10 / 23.1)
    assert right == pytest.approx(CFG.center_us - (1610 - 960) * 10 / 28.7)


def test_usable_lock_stays_inside_the_margin():
    low, high = geo.limits(CFG)
    assert high == pytest.approx(23.1 - 2.0)
    assert low == pytest.approx(-(28.7 - 2.0))
    assert geo.clamp(CFG, 90) == high
    assert geo.angle_for_fraction(CFG, 1.0) == high
    assert geo.angle_for_fraction(CFG, -1.0) == low


def test_split_inner_wheel_slower_and_capped_at_100():
    left, right = geo.split(CFG, 50.0, 15.0)        # left turn: left is inner
    assert left < 50.0 < right
    k = 0.12 * math.tan(math.radians(15)) / (2 * 0.16)
    assert left == pytest.approx(50 * (1 - k))
    left, right = geo.split(CFG, 100.0, 20.0)
    assert max(abs(left), abs(right)) == pytest.approx(100.0)
    assert left / right == pytest.approx((1 - 0.12 * math.tan(math.radians(20)) / 0.32)
                                         / (1 + 0.12 * math.tan(math.radians(20)) / 0.32))


def test_no_split_without_geometry():
    assert geo.split(geo.SteeringConfig(wheelbase_m=0.0), 50, 15) == (50, 50)


def test_speed_cap_eases_toward_lock():
    assert geo.speed_cap(CFG, 0.0, 100, 35) == 100
    assert geo.speed_cap(CFG, geo.limits(CFG)[1], 100, 35) == pytest.approx(35)


def test_twist_conversion_and_no_turn_in_place():
    assert geo.angle_for_twist(CFG, 0.0, 1.0) is None
    angle = geo.angle_for_twist(CFG, 0.5, 0.5)
    assert angle == pytest.approx(math.degrees(math.atan(0.16)))
    # Reversing with a positive yaw rate needs right lock.
    assert geo.angle_for_twist(CFG, -0.5, 0.5) < 0


@pytest.mark.parametrize("center,left,right,ok", [
    (1610, 2000, 960, True),
    (1610, 960, 2000, True),          # mirrored linkage is still valid
    (1610, 1700, 1650, False),        # same side
    (1610, 1630, 960, False),         # too close
    (800, 2000, 960, False),          # out of range
])
def test_pulse_validation(center, left, right, ok):
    assert (geo.validate_pulses(center, left, right) == "") is ok


# -- guards -------------------------------------------------------------------------
def test_stopping_distance_matches_measurements():
    # Full speed: one 120 ms sensor cycle at 69.9 cm/s plus a 9 cm slide.
    assert guards.stopping_cm(100, 69.9, 9.0, 0.12) == pytest.approx(69.9 * 0.12 + 9.0)
    assert guards.stopping_cm(-50, 69.9, 9.0, 0.12) == pytest.approx(34.95 * 0.12 + 2.25)
    assert guards.stopping_cm(0, 69.9, 9.0, 0.12) == 0


GEOM = dict(wheelbase_m=0.16, lidar_x_m=0.115, front_x_m=0.215, rear_x_m=-0.045,
            half_width_m=0.11, lookahead_m=0.5)


def _at(x, y):
    """A return at base_link (x, y), as (bearing, range) about the lidar."""
    dx = x - GEOM["lidar_x_m"]
    return (math.degrees(math.atan2(y, dx)), math.hypot(dx, y))


def test_path_straight_ahead_and_behind():
    ahead = guards.path_clearance_m([_at(0.515, 0.0)], True, 0.0, **GEOM)
    assert ahead == pytest.approx(0.30, abs=0.015)
    behind = guards.path_clearance_m([_at(-0.245, 0.02)], False, 0.0, **GEOM)
    assert behind == pytest.approx(0.20, abs=0.015)
    assert guards.path_clearance_m([_at(-0.245, 0.0)], True, 0.0, **GEOM) is None


def test_path_ignores_a_cabinet_beside_the_car():
    # The 2026-11-01 trap: a flat side 16 cm right of the lidar, running
    # alongside the car. Not in the way straight, at either lock, or reversing.
    wall = [_at(x / 100.0, -0.16) for x in range(-30, 45, 2)]
    assert guards.path_clearance_m(wall, True, 0.0, **GEOM) is None       # straight on
    assert guards.path_clearance_m(wall, False, 0.0, **GEOM) is None      # straight back
    assert guards.path_clearance_m(wall, True, 25.0, **GEOM) is None      # turning away


def test_path_turning_toward_the_side_wall_is_blocked():
    wall = [_at(x / 100.0, -0.16) for x in range(-30, 60, 2)]
    assert guards.path_clearance_m(wall, True, -25.0, **GEOM) is not None


def test_path_arc_sees_what_straight_misses():
    # Ahead-left: clear driving straight, in the way on full left lock.
    target = [_at(0.30, 0.20)]
    assert guards.path_clearance_m(target, True, 0.0, **GEOM) is None
    assert guards.path_clearance_m(target, True, 25.0, **GEOM) is not None


def test_path_ignores_the_robot_itself():
    assert guards.path_clearance_m([_at(0.10, 0.05)], True, 0.0, **GEOM) is None


def test_trim_works_on_magnitude():
    assert _apply_trim(-50, -5) == -45          # slows the wheel in reverse too
    assert _apply_trim(3, -5) == 0              # never flips direction
    assert _apply_trim(0, 10) == 0


def test_deadband_scaling():
    assert _scale(0.5, 18) == 0.0
    assert _scale(100, 18) == pytest.approx(1.0)
    assert _scale(-50, 18) == pytest.approx(-(18 + 82 * 0.5) / 100)


# -- scans --------------------------------------------------------------------------
def _scan(ranges):
    n = len(ranges)
    return SimpleNamespace(angle_min=-math.pi, angle_increment=2 * math.pi / n,
                           range_min=0.02, range_max=12.0, ranges=ranges)


def test_robot_points_and_sector():
    ranges = [math.inf] * 360
    ranges[180] = 1.0           # angle 0: dead ahead
    ranges[270] = 0.5           # +90: left
    ranges[0] = math.nan        # masked
    points = scan_geometry.robot_points(_scan(ranges))
    assert (0.0, 1.0) in [(round(b, 3), r) for b, r in points]
    assert scan_geometry.nearest_in_sector(points, 0, 10) == 1.0
    assert scan_geometry.nearest_in_sector(points, 90, 10) == 0.5
    assert scan_geometry.nearest_in_sector(points, 180, 10) is None
    # A laser mounted facing backwards sees "ahead" behind it.
    flipped = scan_geometry.robot_points(_scan(ranges), math.pi)
    assert scan_geometry.nearest_in_sector(flipped, 180, 10) == 1.0


def test_self_mask():
    mask = scan_geometry.SelfMask(0.22)
    assert not mask.measured and mask.radius(37) == 0.22
    radii = [0.1] * 72
    radii[36] = 0.2             # bucket for bearings 0..5
    mask = scan_geometry.SelfMask(0.22, 5.0, radii)
    assert mask.measured and mask.radius(2.0) == 0.2 and mask.radius(-2.0) == 0.1
    assert not scan_geometry.SelfMask(0.22, 5.0, [0.1] * 10).measured   # does not tile


# -- encoders -------------------------------------------------------------------------
FORWARD_EDGES = [(False, 1), (True, 1), (False, 0), (True, 0)]   # states 0,1,3,2,0


def test_quadrature_counts_both_ways():
    wheel = Wheel("left")
    for is_a, level in FORWARD_EDGES:
        wheel.edge(is_a, level)
    assert wheel.counts == 4 and wheel.skipped == 0
    for is_a, level in [(True, 1), (False, 1), (True, 0), (False, 0)]:   # 0,2,3,1,0
        wheel.edge(is_a, level)
    assert wheel.counts == 0


def test_quadrature_invert_and_lost_edge():
    inverted = Wheel("right", invert=True)
    for is_a, level in FORWARD_EDGES:
        inverted.edge(is_a, level)
    assert inverted.counts == -4
    wheel = Wheel("left")
    wheel.b_level = 1                  # B changed without an edge reaching us
    wheel.edge(True, 1)                # so 0 -> 3: both bits at once
    assert wheel.skipped == 1 and wheel.counts == 0


# -- IR ----------------------------------------------------------------------------------
def _sirc_edges(code):
    """Falling/rising edges (ns) for one SIRC-12 frame."""
    t, edges = 1_000_000, []
    def mark(us):
        nonlocal t
        edges.append((0, t))
        t += us * 1000
        edges.append((1, t))
        t += 600 * 1000
    mark(2400)
    for bit in range(12):
        mark(1200 if code >> bit & 1 else 600)
    return edges


def test_sirc_decode():
    got = []
    decoder = IrDecoder(lambda a, c: got.append(c))
    for level, t in _sirc_edges(0x0F4):
        decoder.edge(level, t)
    assert got == [0x0F4]


def test_nec_decode():
    got = []
    decoder = IrDecoder(lambda a, c: got.append((a, c)))
    value = 0x04 | (0xFB << 8) | (0x10 << 16) | (0xEF << 24)
    t = 1_000_000
    def pulse(mark_us, space_us):
        nonlocal t
        decoder.edge(0, t)
        t += mark_us * 1000
        decoder.edge(1, t)
        t += space_us * 1000
    pulse(9000, 4500)
    for bit in range(32):
        pulse(560, 1690 if value >> bit & 1 else 560)
    decoder.edge(0, t)        # the final space ends at the next fall
    assert got == [(0x04, 0x10)]


# -- lidar ----------------------------------------------------------------------------------
def _sample(start, quality, angle, mm):
    q6 = int(angle * 64)
    d = int(mm * 4)
    return bytes([(quality << 2) | (1 if start else 2), ((q6 & 0x7F) << 1) | 1,
                  q6 >> 7, d & 0xFF, d >> 8])


def test_lidar_parser_rotations_and_resync():
    assert parse_sample(_sample(True, 10, 90.0, 1000)) == (True, 10, 90.0, 1000.0)
    data = (b"\x00\x07" + _sample(True, 10, 0, 500) + _sample(False, 10, 180, 600)
            + _sample(True, 10, 1, 700))
    parser = SampleParser()
    rotations = parser.feed(data, 1.0)
    assert len(rotations) == 1 and len(rotations[0][2]) == 2
    assert parser.resyncs >= 1


# -- misc ------------------------------------------------------------------------------------
def test_ws2812_encoding():
    out = ws2812.encode(np.array([[255, 0, 0]], dtype=np.uint8), 255, "GRB")
    assert len(out) == 24
    assert out[:8] == [0x80] * 8           # green byte first, all zero bits
    assert out[8:16] == [0xF8] * 8         # red byte, all one bits


def test_pca_prescale_50hz():
    assert prescale_for(50) == 121


def test_imu_upside_down_mount_flips_y_and_z():
    r = rotation(180, 0, 0)
    assert np.allclose(r @ [0, 0, -1], [0, 0, 1])          # gravity up again
    assert np.allclose(r @ [0, 0, -2.0], [0, 0, 2.0])      # a left turn reads +z
    assert np.allclose(r @ [1, 0, 0], [1, 0, 0])


def test_nudge_room_is_distance_plus_slide_and_margin():
    assert guards.nudge_room_cm(3.0, 0.0, 9.0, 1.5) == pytest.approx(4.5)
    assert guards.nudge_room_cm(3.0, 30.0, 9.0, 1.5) == pytest.approx(3.0 + 0.81 + 1.5)
    assert guards.nudge_room_cm(-1.0, 30.0, 9.0, 1.5) == pytest.approx(0.81 + 1.5)   # done: margin only
