"""
Closed-loop straight drive: holds the car's heading with the steering servo.

While the car is driving straight, the gyro's Z rate says whether it is
yawing, and the loop trims the steering angle until it stops. Both rear
wheels run at the commanded speed; the correction is an angle in degrees.
Only used when the driver is not steering -- a deliberate turn is a
rotation, and regulating it to zero would cancel it.

The gyro is noisy while driving, so the rate is oversampled at
DRIVE_SAMPLE_HZ, averaged within each control step and smoothed across
steps. The drift is a steady offset and the vibration is fast noise, so
filtering separates them.

Off by default (DRIVE_CLOSED_LOOP) until the steering gains are tuned
(T-093i): untuned, a heading loop on a steering servo weaves.

    drive.device().go(60)       # straight, heading held
    drive.device().release()    # hand the motors back without braking
    drive.device().stop()       # brake
"""

from __future__ import annotations

import logging
import threading
import time

from . import imu, motors
from .. import config

log = logging.getLogger(__name__)


class StraightDrive:
    """Holds a commanded speed and trims the steering to keep the heading."""

    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._target = 0.0
        self._correction = 0.0      # steering degrees, positive left
        self._integral = 0.0
        self._running = False
        self._thread: threading.Thread | None = None
        self._last_update = 0.0
        self._yaw = 0.0             # filtered yaw rate, deg/s
        self.enabled = bool(getattr(config, "DRIVE_CLOSED_LOOP", False))

    # -- public ------------------------------------------------------------
    def go(self, speed: float) -> None:
        """Drive straight at -100..100. Closed loop if the IMU is up."""
        speed = max(-100.0, min(100.0, float(speed)))
        with self._lock:
            if abs(speed) < 1.0:
                self._target = 0.0
                self._reset_loop()
                motors.stop()
                return

            # a direction change invalidates the accumulated correction
            if self._target and (speed > 0) != (self._target > 0):
                self._reset_loop()

            self._target = speed
            self._apply()

        # Started even when disabled: the loop still filters the yaw rate so
        # an open-loop run reports a comparable baseline. It simply does not
        # touch the motors in that case.
        if not self._running:
            self._start()

    def stop(self) -> None:
        self.release()
        motors.stop()

    def release(self) -> None:
        """Stop writing the motors, without braking. For handing over to a
        steered command mid-drive: stop() would brake for one tick first."""
        with self._lock:
            self._target = 0.0
            self._reset_loop()

    def status(self) -> dict:
        with self._lock:
            command = {"speed": round(self._target, 1),
                       "angle": round(self._correction, 2)}
            return {
                "enabled": self.enabled,
                "target": round(self._target, 1),
                "correction": round(self._correction, 2),
                "bias": self._bias(),
                "command": command,
                "closed": self._running,
                "yaw_rate": round(self._yaw, 2),
                "yaw_raw": round(imu.imu().gyro[2], 2),
            }

    # -- internals ---------------------------------------------------------
    def _reset_loop(self) -> None:
        # Seed the integral with the known steady-state steering trim rather
        # than rediscovering it every time, so the loop only has to trim.
        # Clamped the same way the loop clamps its own output.
        bias = self._bias()
        limit = self._clamp(self._target)
        if limit:
            bias = max(-limit, min(limit, bias))
        ki = self._gains()[1]
        self._integral = (bias / ki) if ki else 0.0
        self._correction = bias

    def _bias(self) -> float:
        return config.DRIVE_STEER_TRIM_DEG

    def _gains(self) -> tuple[float, float]:
        return config.DRIVE_STEER_KP, config.DRIVE_STEER_KI

    def _clamp(self, target: float) -> float:
        # A steering angle buys the same curvature at any speed, so the
        # limit does not scale with speed.
        return config.DRIVE_STEER_MAX_DEG

    def _apply(self) -> None:
        """Snapshot the command under the lock, write it outside."""
        with self._lock:
            args = (self._target, self._correction)
        motors.steer(*args)

    def _start(self) -> None:
        sensor = imu.imu()
        if not sensor.available:
            log.warning("closed-loop drive disabled: IMU unavailable")
            self.enabled = False
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="drive", daemon=True)
        self._thread.start()
        log.info("closed-loop drive engaged")

    def _loop(self) -> None:
        sensor = imu.imu()
        period = 1.0 / max(1.0, config.DRIVE_UPDATE_HZ)
        kp, ki = self._gains()

        sample_period = 1.0 / max(1.0, config.DRIVE_SAMPLE_HZ)
        alpha = config.DRIVE_YAW_SMOOTHING

        while self._running:
            # Oversample across the control interval rather than taking one
            # reading: a single sample is mostly vibration.
            batch = []
            deadline = time.monotonic() + period
            while time.monotonic() < deadline:
                batch.append(sensor.gyro[2])
                time.sleep(sample_period)
            if batch:
                mean = sum(batch) / len(batch)
                self._yaw = alpha * mean + (1.0 - alpha) * self._yaw

            with self._lock:
                target = self._target

            if not self.enabled:
                continue                       # monitoring only

            if abs(target) < config.DRIVE_MIN_SPEED:
                with self._lock:
                    if not target:
                        self._reset_loop()
                        self._yaw = 0.0
                continue

            clamp = self._clamp(target)

            yaw_rate = self._yaw               # filtered, deg/s
            if abs(yaw_rate) < config.DRIVE_YAW_DEADBAND:
                yaw_rate = 0.0

            # A positive gyro Z is a leftward yaw, and countering that means
            # steering right, a negative angle. Getting this backwards turns
            # the loop into positive feedback: the correction climbs, the yaw
            # climbs with it, and the car curves harder than open loop.
            # Reversing on a left lock yaws the car right, hence the flip.
            error = -yaw_rate
            if target < 0:
                error = -error                 # reversing flips the geometry

            with self._lock:
                self._integral += error * period
                if ki:
                    self._integral = max(-clamp / ki, min(clamp / ki, self._integral))
                correction = kp * error + ki * self._integral
                self._correction = max(-clamp, min(clamp, correction))

            self._apply()

        log.info("closed-loop drive stopped")

    def shutdown(self) -> None:
        self._running = False
        thread, self._thread = self._thread, None
        if thread:
            thread.join(timeout=1.0)
        try:
            motors.stop()
        except Exception:
            pass


_device: StraightDrive | None = None
_device_lock = threading.Lock()


def device() -> StraightDrive:
    global _device
    with _device_lock:
        if _device is None:
            _device = StraightDrive()
        return _device


def shutdown() -> None:
    global _device
    with _device_lock:
        if _device is not None:
            _device.shutdown()
            _device = None
