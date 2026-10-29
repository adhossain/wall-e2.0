"""
Ackermann steering geometry: servo pulses, usable lock, rear-wheel split,
speed cap. Pure functions over a SteeringConfig, so it can be tested without
hardware and shared by the base node and the steering_centre tool.

Sign convention: positive angle steers LEFT. That matches the gyro (after
the IMU node's mounting correction), where positive Z is a leftward yaw, so
odometry and steering agree about which way is which. Hiwonder's Arduino
code uses the opposite sign; their formulas are mirrored here, not copied.

    turn radius      = wheelbase / tan(angle)
    v_inner, v_outer = v * (1 -/+ k),  k = track * tan(angle) / (2 * wheelbase)

Angle to pulse is NOT the datasheet's 2000/pi us per radian. It is
interpolated, per side, between the measured centre pulse and the measured
pulse at each lock, because this linkage is strongly asymmetric (410 us of
travel left of centre against 630 us right, measured 2026-10-27) and the
derived figure has been wrong on this machine before.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

PULSE_RANGE_US = (900, 2100)   # well inside the LD-1501MG's 500-2500 us
MIN_LOCK_SPAN_US = 50          # each lock at least this far from centre


@dataclass
class SteeringConfig:
    center_us: float = 1610.0
    left_lock_us: float = 2000.0
    right_lock_us: float = 960.0
    left_lock_deg: float = 23.1
    right_lock_deg: float = 28.7
    margin_deg: float = 2.0
    wheelbase_m: float = 0.16       # 0 = unknown: no rear-wheel split
    track_m: float = 0.12

    def calibration(self, channel: int) -> dict:
        """The shape the web UI's calibration sliders expect."""
        return {"channel": channel,
                "center_us": int(round(self.center_us)),
                "left_lock_us": int(round(self.left_lock_us)),
                "right_lock_us": int(round(self.right_lock_us)),
                "range_us": list(PULSE_RANGE_US)}


def limits(cfg: SteeringConfig) -> tuple[float, float]:
    """(right, left) usable angles in degrees, inside the mechanical stops.

    A servo held against a stop stalls and drags the 5 V rail the Pi shares,
    so the usable range stops margin_deg short of each measured lock.
    """
    return (-(cfg.right_lock_deg - cfg.margin_deg), cfg.left_lock_deg - cfg.margin_deg)


def clamp(cfg: SteeringConfig, angle: float) -> float:
    low, high = limits(cfg)
    return max(low, min(high, float(angle)))


def pulse_us(cfg: SteeringConfig, angle: float) -> float:
    """Servo pulse for a steering angle, interpolated per side."""
    angle = clamp(cfg, angle)
    if angle >= 0:
        return cfg.center_us + (cfg.left_lock_us - cfg.center_us) * angle / cfg.left_lock_deg
    return cfg.center_us + (cfg.right_lock_us - cfg.center_us) * -angle / cfg.right_lock_deg


def angle_for_fraction(cfg: SteeringConfig, fraction: float) -> float:
    """Steering angle for -1..1 of the usable lock, positive left. The UI,
    the IR remote and the behaviours steer in fractions so they need no
    knowledge of the measured locks."""
    fraction = max(-1.0, min(1.0, float(fraction)))
    low, high = limits(cfg)
    return fraction * (high if fraction >= 0 else -low)


def split(cfg: SteeringConfig, speed: float, angle: float) -> tuple[float, float]:
    """Rear wheel speeds (left, right) for a centreline speed and angle.

    If the outer wheel would exceed 100 both are scaled down together, so
    the turn keeps its radius rather than flattening out at full throttle.
    """
    if not angle or not speed or not cfg.wheelbase_m or not cfg.track_m:
        return float(speed), float(speed)
    k = cfg.track_m * math.tan(math.radians(angle)) / (2.0 * cfg.wheelbase_m)
    left = speed * (1.0 - k)        # left is the inner wheel on a left turn
    right = speed * (1.0 + k)
    peak = max(abs(left), abs(right))
    if peak > 100.0:
        left, right = left * 100.0 / peak, right * 100.0 / peak
    return left, right


def speed_cap(cfg: SteeringConfig, angle: float, max_speed: float,
              speed_at_lock: float) -> float:
    """Top-heavy on a mast: allow less speed the harder it is turning,
    easing linearly from max_speed straight ahead to speed_at_lock."""
    low, high = limits(cfg)
    lock = high if angle >= 0 else -low
    fraction = min(1.0, abs(angle) / lock) if lock > 0 else 0.0
    return max_speed - (max_speed - speed_at_lock) * fraction


def angle_for_twist(cfg: SteeringConfig, v: float, omega: float) -> float | None:
    """Steering angle (deg) for a body velocity, or None if it cannot be
    expressed (no forward motion: this car cannot turn in place)."""
    if abs(v) < 1e-3 or not cfg.wheelbase_m:
        return None
    return math.degrees(math.atan(cfg.wheelbase_m * omega / v))


def validate_pulses(center: float, left: float, right: float) -> str:
    """Empty string if this centre/lock set is usable, else why not."""
    low, high = PULSE_RANGE_US
    for name, value in (("centre", center), ("left lock", left), ("right lock", right)):
        if not low <= value <= high:
            return f"{name} pulse must be {low}-{high} us"
    left_span = left - center
    right_span = right - center
    if left_span * right_span >= 0:
        return "left and right locks must be on opposite sides of centre"
    if min(abs(left_span), abs(right_span)) < MIN_LOCK_SPAN_US:
        return f"each lock must be at least {MIN_LOCK_SPAN_US} us from centre"
    return ""
