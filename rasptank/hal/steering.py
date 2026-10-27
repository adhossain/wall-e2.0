"""
Ackermann steering: the front-wheel servo and the rear-wheel speed split.

Nothing here moves the car on its own -- motors.steer() calls in, and that
is where the guards live.

Sign convention: positive angle steers LEFT. That matches the gyro, where
positive Z is a leftward yaw, so the yaw loop and the odometry agree with
the steering about which way is which. Hiwonder's Arduino code uses the
opposite sign; their formulas are mirrored here, not copied.

    steering angle   = atan(wheelbase / r), clamped inside the measured locks
    v_inner, v_outer = v * (1 -/+ k),  k = track * tan(angle) / (2 * wheelbase)

The rear wheels still need that split: the outer one covers more ground in
a turn, and driving both at one speed scrubs. Until the wheelbase and track
are measured (T-093a) there is no split: both wheels get the same speed,
which scrubs a little in tight turns but steers fine.

Angle to pulse is NOT the datasheet's 2000/pi us per radian. It is
interpolated, per side, between the measured centre pulse and the measured
pulse at each lock, because Ackermann linkages are rarely symmetric and the
derived figure has been wrong on this machine before.

Centre the wheels by hand after a crash with:
    python -m rasptank.hal.steering centre
"""

from __future__ import annotations

import logging
import math
import sys
import threading

from . import pca9685
from .. import config

log = logging.getLogger(__name__)

_lock = threading.RLock()
_angle = 0.0
_warned = ""
_calibrated = False


def _ensure_calibration() -> None:
    """Apply the pulses saved from the UI, once, before the servo is driven.

    The firmware picks these up through servos.controller(), but a
    standalone tool that only imports motors never does -- so encoder_cal.py
    drove off course using the config default (1650 us) while the saved
    centre was 1590. Doing it here means every path that can move the
    steering gets the calibrated pulses, instead of each tool remembering.
    """
    global _calibrated
    if _calibrated:
        return
    _calibrated = True
    try:
        config.load_calibration()
    except Exception as exc:
        log.warning("could not load saved steering calibration: %s", exc)


def ready() -> tuple[bool, str]:
    """Whether steering can be commanded, and if not, why."""
    if config.STEER_CHANNEL is None:
        return False, "STEER_CHANNEL not set"
    return True, ""


def _geometry() -> bool:
    return (config.ACKERMANN_WHEELBASE_M is not None
            and config.ACKERMANN_TRACK_M is not None)


def limits() -> tuple[float, float]:
    """(right, left) usable angles in degrees, inside the mechanical stops.

    A servo held against a stop stalls and drags the 5 V rail the Pi shares,
    so the usable range stops STEER_MARGIN_DEG short of each measured lock.
    """
    margin = config.STEER_MARGIN_DEG
    return (-(config.STEER_RIGHT_LOCK_DEG - margin),
            config.STEER_LEFT_LOCK_DEG - margin)


def clamp(angle: float) -> float:
    low, high = limits()
    return max(low, min(high, float(angle)))


def pulse_us(angle: float) -> float:
    """Servo pulse for a steering angle, interpolated per side."""
    _ensure_calibration()       # reads the STEER_*_US constants directly
    angle = clamp(angle)
    centre = config.STEER_CENTER_US
    if angle >= 0:
        span = config.STEER_LEFT_LOCK_US - centre
        return centre + span * angle / config.STEER_LEFT_LOCK_DEG
    span = config.STEER_RIGHT_LOCK_US - centre
    return centre + span * -angle / config.STEER_RIGHT_LOCK_DEG


def split(speed: float, angle: float) -> tuple[float, float]:
    """Rear wheel speeds (left, right) for a centreline speed and angle.

    If the outer wheel would exceed 100 both are scaled down together, so
    the turn keeps its radius rather than flattening out at full throttle.
    """
    if not angle or not speed or not _geometry():
        return float(speed), float(speed)
    k = (config.ACKERMANN_TRACK_M * math.tan(math.radians(angle))
         / (2.0 * config.ACKERMANN_WHEELBASE_M))
    left = speed * (1.0 - k)        # left is the inner wheel on a left turn
    right = speed * (1.0 + k)
    peak = max(abs(left), abs(right))
    if peak > 100.0:
        left, right = left * 100.0 / peak, right * 100.0 / peak
    return left, right


def angle_for_fraction(fraction: float) -> float:
    """Steering angle for -1..1 of the usable lock, positive left. The UI
    and the IR remote steer in fractions so they need no knowledge of the
    measured locks."""
    fraction = max(-1.0, min(1.0, float(fraction)))
    low, high = limits()
    return fraction * (high if fraction >= 0 else -low)


def set_angle(angle: float) -> float:
    """Point the front wheels. Returns the angle actually commanded."""
    global _angle, _warned
    ok, why = ready()
    if not ok:
        # Straight ahead needs no servo; anything else is refused, loudly.
        if angle and why != _warned:
            _warned = why
            log.error("steering refused: %s", why)
        return 0.0
    _ensure_calibration()
    angle = clamp(angle)
    with _lock:
        pca9685.device().set_pulse_us(config.STEER_CHANNEL, pulse_us(angle))
        _angle = angle
    return angle


def current() -> float:
    return _angle


# -- calibration from the UI ------------------------------------------------
PULSE_RANGE_US = (900, 2100)   # well inside the LD-1501MG's 500-2500 us
MIN_LOCK_SPAN_US = 50          # each lock at least this far from centre
_CAL_KEYS = {"center": "STEER_CENTER_US",
             "left": "STEER_LEFT_LOCK_US",
             "right": "STEER_RIGHT_LOCK_US"}


def calibration() -> dict:
    return {"channel": config.STEER_CHANNEL,
            "center_us": config.STEER_CENTER_US,
            "left_lock_us": config.STEER_LEFT_LOCK_US,
            "right_lock_us": config.STEER_RIGHT_LOCK_US,
            "range_us": list(PULSE_RANGE_US)}


def calibrate(which: str, pulse: float) -> str:
    """Set the centre or one lock pulse, and point the wheels there so the
    effect can be seen. Returns an error message, or empty on success.

    Takes effect at once but is not saved; save_calibration() does that.
    The locks are absolute pulses, so moving the centre does not move them.
    """
    global _angle
    if config.STEER_CHANNEL is None:
        return "STEER_CHANNEL not set"
    if which not in _CAL_KEYS:
        return "expected center, left or right"
    pulse = int(round(pulse))
    low, high = PULSE_RANGE_US
    if not low <= pulse <= high:
        return f"pulse must be {low}-{high} us"
    values = {key: getattr(config, name) for key, name in _CAL_KEYS.items()}
    values[which] = pulse
    left_span = values["left"] - values["center"]
    right_span = values["right"] - values["center"]
    if left_span * right_span >= 0:
        return "left and right locks must be on opposite sides of centre"
    if min(abs(left_span), abs(right_span)) < MIN_LOCK_SPAN_US:
        return f"each lock must be at least {MIN_LOCK_SPAN_US} us from centre"
    setattr(config, _CAL_KEYS[which], pulse)
    with _lock:
        pca9685.device().set_pulse_us(config.STEER_CHANNEL, pulse)
        _angle = {"center": 0.0,
                  "left": config.STEER_LEFT_LOCK_DEG,
                  "right": -config.STEER_RIGHT_LOCK_DEG}[which]
    return ""


def save_calibration() -> dict:
    """Persist the current pulses to calibration.json."""
    data = config.read_calibration()
    cal = calibration()
    data["steering"] = {key: cal[key] for key in ("center_us", "left_lock_us", "right_lock_us")}
    config.save_calibration(data)
    return data["steering"]


def centre() -> None:
    """Wheels straight. Safe to call when steering is not configured."""
    global _angle
    if config.STEER_CHANNEL is None:
        return
    _ensure_calibration()
    with _lock:
        pca9685.device().set_pulse_us(config.STEER_CHANNEL, config.STEER_CENTER_US)
        _angle = 0.0


def shutdown() -> None:
    """Centre on the way out: a stopped process leaves the servo holding its
    last angle, and the next boot would start mid-turn."""
    try:
        centre()
    except Exception as exc:
        log.error("could not centre steering on shutdown: %s", exc)


if __name__ == "__main__":
    if sys.argv[1:] == ["centre"]:
        config.load_calibration()   # the centre saved from the UI, if any
        centre()
        print(f"steering centred: channel {config.STEER_CHANNEL}, "
              f"{config.STEER_CENTER_US} us")
    else:
        print("usage: python -m rasptank.hal.steering centre")
