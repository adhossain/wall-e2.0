"""
Rear-wheel drive with servo steering (the Hiwonder Ackermann car).

Speeds are always -100..100, positive forward. Steering angles are degrees,
positive LEFT. The board's H-bridge is fed by two PCA9685 channels per
motor, driven in slow-decay mode so that zero throttle brakes rather than
coasts -- the car stops where you let go of the button.

steer() is the choke point: every path that moves the car ends there, so
the cliff and collision guards live there and nowhere else. The car cannot
turn in place; a spin request is refused with a stop.

The tracked chassis this replaced is in the *.before-car-ui backups.
"""

from __future__ import annotations

import logging
import math
import threading

from . import pca9685, steering
from .. import config

log = logging.getLogger(__name__)

_lock = threading.RLock()
_last = (0.0, 0.0)


def _scale(speed: float) -> float:
    """Map 0..100 onto deadband..100 so small commands still move the wheels."""
    magnitude = min(100.0, abs(float(speed)))
    if magnitude < 1.0:
        return 0.0
    band = config.MOTOR_DEADBAND
    scaled = band + (100.0 - band) * (magnitude / 100.0)
    return scaled / 100.0 if speed >= 0 else -scaled / 100.0


def _apply_trim(speed: float, trim: float) -> float:
    """Apply trim to the magnitude, never to the signed value.

    Trim compensates for mechanical drag on one wheel. Adding it to the
    signed speed looks right going forwards and is wrong in reverse: at
    left = -50 a trim of -5 gives -55, speeding that wheel up when the
    intent was to slow it down, so a robot tuned to drive straight pulls
    the other way when backing up.

    Working on the magnitude also stops a negative trim from flipping a
    wheel into reverse on small commands: +3 with a trim of -5 used to
    come out as -2.

    Note math.copysign is the wrong tool here -- copysign(-5, 50) is +5,
    which would silently turn every negative trim positive.
    """
    if not speed:
        return 0.0
    direction = 1.0 if speed > 0 else -1.0
    magnitude = max(0.0, min(100.0, abs(speed) + trim))
    return magnitude * direction


def _set_port(port: int, throttle: float) -> None:
    """Drive one motor port.

    The HAT V3's H-bridge expects direct PWM duty on each half:
      forward:  IN1 = speed,  IN2 = 0
      reverse:  IN1 = 0,      IN2 = speed
      brake:    IN1 = full,   IN2 = full

    Both inputs HIGH is the brake on a DRV8833; both LOW is coast. Getting
    that backwards made every motors.stop() free-wheel, and the old tank slid
    ~61 cm from full speed instead of ~8.
    This matches the adafruit_motor.DCMotor slow-decay convention used
    in the official HAT V3 example code.
    """
    in1, in2 = config.MOTOR_CHANNELS[port]
    pwm = pca9685.device()
    throttle = max(-1.0, min(1.0, throttle))
    full = 4095
    if throttle > 0:
        pwm.set_duty(in1, int(full * throttle))
        pwm.set_duty(in2, 0)
    elif throttle < 0:
        pwm.set_duty(in1, 0)
        pwm.set_duty(in2, int(full * -throttle))
    else:
        pwm.set_duty(in1, full)
        pwm.set_duty(in2, full)      # both high = brake


def _cliff_blocks(speed: float) -> bool:
    """True if this command drives forward and there is a drop ahead.

    speed is the signed centreline speed.

    The guard lives here, at the one point every caller funnels through,
    because guarding further up did not hold: the command dispatcher, the
    behaviours, the camera follow mode and the yaw loop all drive the wheels,
    and each one had to remember. Pressing forward repeatedly at an edge
    ratcheted the robot over it 1.8 cm at a time while a downstream watchdog
    tried to undo each command after the fact. Reversing is never blocked:
    on this car it is the only way away from an edge.
    """
    if not getattr(config, "CLIFF_BLOCKS_MANUAL", False):
        return False
    if speed <= 0:
        return False
    try:
        from . import cliff
        return cliff.sensor().blocks_forward()
    except Exception as exc:
        # Fails open so a broken guard cannot immobilise the robot -- but it
        # says so. Swallowing this silently meant a guard that never fired
        # looked identical to a guard that was working.
        global _guard_error
        if str(exc) != _guard_error:
            _guard_error = str(exc)
            log.error("cliff guard failed, forward NOT protected: %s", exc)
        return False


def _stopping_cm(speed: float) -> float:
    """How far the robot travels between a sensor reading and coming to rest.

    Two parts. The sonar updates about every 120 ms per sensor with front and
    rear interleaved, so at speed the robot covers real distance between
    readings. Then braking from full speed slides some distance, scaling
    roughly with the square of speed. The figures in config are guesses for
    this car until measured (T-093f, T-093g).
    """
    fraction = min(1.0, abs(speed) / 100.0)
    velocity = config.COLLISION_TOP_SPEED_CMS * fraction
    latency = velocity * config.COLLISION_SENSOR_LATENCY_S
    brake = config.COLLISION_BRAKE_CM * fraction * fraction
    return latency + brake


def _lidar_clearance_cm(speed: float) -> float | None:
    """Nearest lidar return in the path, as bumper clearance in cm, or None.

    None means "not looking" -- no lidar, disabled, or a stale scan -- and
    the caller must not read that as clear.

    The sector is centred on the direction of travel and WIDENED by the
    heading swing the car will make before it can stop, rather than being
    swung to one side. Widening looks at both sides of the arc, so it errs
    toward stopping early; swinging could point the sector past something
    dead ahead.
    """
    if not getattr(config, "LIDAR_GUARD", False):
        return None
    try:
        from . import lidar as lidar_module
        device = lidar_module.device()
        if not device.available:
            return None

        stop_m = (config.COLLISION_MIN_CM + _stopping_cm(speed)) / 100.0
        swing = 0.0
        angle = steering.current()
        wheelbase = config.ACKERMANN_WHEELBASE_M
        if angle and wheelbase:
            radius = wheelbase / math.tan(math.radians(abs(angle)))
            swing = math.degrees(stop_m / radius) if radius else 0.0

        centre = 0.0 if speed > 0 else 180.0
        half = config.LIDAR_GUARD_HALF_WIDTH_DEG + abs(swing)
        nearest = device.nearest_in_sector(centre, min(90.0, half))
        if nearest is None:
            return None
        overhang = config.LIDAR_FRONT_M if speed > 0 else config.LIDAR_REAR_M
        return max(0.0, nearest - overhang) * 100.0
    except Exception as exc:
        global _guard_error
        if str(exc) != _guard_error:
            _guard_error = str(exc)
            log.error("lidar guard failed, falling back to sonar alone: %s", exc)
        return None


def _collision_blocks(speed: float) -> tuple[bool, str]:
    """Refuse to drive into something the sonar can see.

    Applies in every mode -- manual, avoid, follow, camera -- because it sits
    at the one point every mode drives through. Forward motion is checked
    against the front sensor, reverse against the rear.

    The threshold is not a fixed distance: it is the minimum gap plus the
    distance the robot will travel before it can stop from this speed. A
    fixed 5 cm at full speed would mean hitting the wall, since the robot
    covers about 18 cm between the reading and standing still.

    A sensor with no trustworthy reading blocks, with one exception: one
    pinned at max range for ULTRASONIC_PINNED_LIMIT reads. That reads
    exactly like open floor, so failing closed on it would strand the robot
    in the middle of an empty room. Every other way of having no reading --
    silence from the sensor, a stale thread, nothing measured yet -- means
    the robot is driving blind in that direction, and it stops. The opposite
    direction is unaffected, so it can always back out of its own guard.
    """
    if not getattr(config, "COLLISION_GUARD", False):
        return False, ""
    if speed == 0:
        return False, ""
    try:
        from . import gpio_devices
        ranger = gpio_devices.ranger()
        which = "front" if speed > 0 else "rear"
        if which == "rear" and ranger.rear is None:
            return False, ""
        distance = ranger.value(which)
    except Exception:
        return False, ""

    limit = config.COLLISION_MIN_CM + _stopping_cm(speed)
    lidar_cm = _lidar_clearance_cm(speed)

    if distance is None:
        fault = ranger.status()[which]["fault"]
        # "no echo" is the pinned-at-max-range fault, which open floor
        # produces too. Everything else means the robot cannot see.
        blind = not ("no echo" in fault) or config.COLLISION_BLOCK_ON_FAULT
        # A working lidar covers for a sonar that cannot see: that is the
        # point of having two. Only stop for a blind sonar when the lidar
        # is not answering either.
        if blind and lidar_cm is None:
            return True, f"{which} sonar unusable: {fault or 'no reading yet'}"
    elif distance <= limit:
        return True, f"{which} obstacle at {distance:.0f} cm (limit {limit:.0f})"

    # Whichever sees less wins. The sonar misses walls it meets at an angle;
    # the lidar misses glass. Either one may be the only sensor that sees.
    if lidar_cm is not None and lidar_cm <= limit:
        return True, f"{which} obstacle at {lidar_cm:.0f} cm by lidar (limit {limit:.0f})"
    return False, ""


_last_block_reason = ""
_guard_error = ""
_spin_warned = False


def _guard(speed: float) -> str:
    """Why a command at this signed centreline speed is refused, or empty."""
    global _last_block_reason
    reason = ""
    if _cliff_blocks(speed):
        reason = "cliff ahead"
    else:
        blocked, why = _collision_blocks(speed)
        if blocked:
            reason = why
    if reason and reason != _last_block_reason:
        log.warning("drive refused: %s", reason)
    _last_block_reason = reason
    return reason


def _output(left: float, right: float) -> None:
    """Write the two rear-wheel commands to the H-bridges. Unguarded: only
    steer() calls this, after the guards have had their say."""
    global _last
    with _lock:
        left = _apply_trim(left, config.MOTOR_LEFT_TRIM)
        right = _apply_trim(right, config.MOTOR_RIGHT_TRIM)
        _last = (left, right)
        left_throttle = _scale(left)
        right_throttle = _scale(right)
        if config.MOTOR_LEFT_INVERT:
            left_throttle = -left_throttle
        if config.MOTOR_RIGHT_INVERT:
            right_throttle = -right_throttle
        _set_port(config.MOTOR_LEFT_PORT, left_throttle)
        _set_port(config.MOTOR_RIGHT_PORT, right_throttle)


def _speed_cap(angle: float) -> float:
    """Top-heavy on a mast: allow less speed the harder it is turning."""
    low, high = steering.limits()
    lock = high if angle >= 0 else -low
    fraction = min(1.0, abs(angle) / lock) if lock else 0.0
    top = config.ACKERMANN_MAX_SPEED
    return top - (top - config.ACKERMANN_SPEED_AT_LOCK) * fraction


def steer(speed: float, angle: float) -> None:
    """Centreline speed -100..100 and steering angle in degrees, positive
    left. Every path that moves the car ends here.

    The steering is set even when the throttle is refused. Turning the front
    wheels does not move the car, and the escape from a refusal (reverse
    out, on a lock) needs them pointing the right way first.
    """
    angle = steering.set_angle(angle)
    cap = _speed_cap(angle)
    speed = max(-cap, min(cap, float(speed)))
    if _guard(speed):
        speed = 0.0
    _output(*steering.split(speed, angle))


def drive(speed: float, turn: str = "mid") -> None:
    """Helper for the behaviours and camera modes.

    speed : -100..100, negative reverses
    turn  : 'mid' straight, 'left'/'right' at config.TURN_FRACTION of the
            lock, 'spinleft'/'spinright' refused -- this car cannot pivot
    """
    global _spin_warned
    if turn in ("spinleft", "spinright"):
        if not _spin_warned:
            _spin_warned = True
            log.error("spin refused: this chassis cannot turn in place")
        stop()
        return
    _spin_warned = False
    if turn == "left":
        steer(speed, steering.angle_for_fraction(config.TURN_FRACTION))
    elif turn == "right":
        steer(speed, steering.angle_for_fraction(-config.TURN_FRACTION))
    else:
        steer(speed, 0.0)


def stop() -> None:
    """Brake. The front wheels stay pointed where they were: centring on
    every stop would twitch them mid-manoeuvre."""
    steer(0.0, steering.current())


def coast() -> None:
    """Release the H-bridge completely; the rear wheels free-wheel."""
    global _last
    with _lock:
        _last = (0.0, 0.0)
        pwm = pca9685.device()
        for port in (config.MOTOR_LEFT_PORT, config.MOTOR_RIGHT_PORT):
            for channel in config.MOTOR_CHANNELS[port]:
                pwm.release(channel)


def current() -> tuple[float, float]:
    return _last


def current_angle() -> float:
    """Steering angle in degrees, positive left."""
    return steering.current()


def blocked_reason() -> str:
    """Why the last drive command was refused, or empty."""
    return _last_block_reason


def shutdown() -> None:
    try:
        stop()
        coast()
    except Exception:
        pass
    steering.shutdown()
