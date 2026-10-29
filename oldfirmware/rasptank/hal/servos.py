"""
Servo motion for the camera gimbal (pan and tilt).

The original firmware ran six separate ServoCtrl threads, each of which
constructed its own PCA9685 object at the same address and rebuilt an
adafruit Servo object on *every single angle write*. That is why the arm
stuttered. Here one thread owns all channels, steps them toward their
targets at a controlled rate, and writes straight to the shared chip.

Two ways to command a joint:
  jog(channel, +1)   hold-to-move, as the web UI's arrow buttons do
  move_to(channel, angle)  go to an absolute angle at a set speed
"""

from __future__ import annotations

import threading
import time

from . import pca9685
from .. import config

_TICK = 0.02            # 50 Hz update loop
DEFAULT_JOG_SPEED = 70.0    # degrees per second
DEFAULT_MOVE_SPEED = 120.0


class ServoController(threading.Thread):
    daemon = True

    def __init__(self) -> None:
        super().__init__(name="servos")
        self._lock = threading.RLock()
        self._pwm = pca9685.device()
        self.home = dict(config.SERVO_HOME)
        self.angle = dict(config.SERVO_HOME)
        self.target = dict(config.SERVO_HOME)
        self.speed = {ch: DEFAULT_MOVE_SPEED for ch in config.SERVO_HOME}
        self.jog_velocity = {ch: 0.0 for ch in config.SERVO_HOME}
        self._running = True

    # -- limits ------------------------------------------------------------
    def _clamp(self, channel: int, angle: float) -> float:
        low, high = config.SERVO_LIMITS.get(channel, (0, config.SERVO_RANGE_DEG))
        return max(float(low), min(float(high), float(angle)))

    def _write(self, channel: int, angle: float) -> None:
        self._pwm.set_angle(channel, angle)

    # -- commands ----------------------------------------------------------
    def move_to(self, channel: int, angle: float, speed: float | None = None) -> None:
        with self._lock:
            if channel not in self.angle:
                return
            self.jog_velocity[channel] = 0.0
            self.target[channel] = self._clamp(channel, angle)
            self.speed[channel] = float(speed or DEFAULT_MOVE_SPEED)

    def move_relative(self, channel: int, delta: float, speed: float | None = None) -> None:
        with self._lock:
            self.move_to(channel, self.target.get(channel, 90) + delta, speed)

    def jog(self, channel: int, direction: int, speed: float | None = None) -> None:
        """direction: +1, -1 or 0. Applies the per-channel direction sign."""
        with self._lock:
            if channel not in self.angle:
                return
            sign = config.SERVO_DIRECTION.get(channel, 1)
            self.jog_velocity[channel] = direction * sign * float(speed or DEFAULT_JOG_SPEED)

    def stop_jog(self, channel: int) -> None:
        with self._lock:
            if channel in self.jog_velocity:
                self.jog_velocity[channel] = 0.0
                self.target[channel] = self.angle[channel]

    def stop_all_jogs(self) -> None:
        for channel in list(self.jog_velocity):
            self.stop_jog(channel)

    def go_home(self, channels=None) -> None:
        for channel in (channels if channels is not None else list(self.home)):
            self.move_to(channel, self.home[channel])

    def snap_home(self) -> None:
        """Jump straight to the home pose without ramping -- used at boot."""
        with self._lock:
            for channel, angle in self.home.items():
                angle = self._clamp(channel, angle)
                self.angle[channel] = angle
                self.target[channel] = angle
                self.jog_velocity[channel] = 0.0
                self._write(channel, angle)

    # -- calibration -------------------------------------------------------
    def nudge_home(self, channel: int, delta: float) -> float:
        with self._lock:
            if channel not in self.home:
                return 0.0
            self.home[channel] = self._clamp(channel, self.home[channel] + delta)
            self.angle[channel] = self.home[channel]
            self.target[channel] = self.home[channel]
            self._write(channel, self.home[channel])
            return self.home[channel]

    def set_home(self, channel: int, angle: float) -> None:
        with self._lock:
            if channel in self.home:
                self.home[channel] = self._clamp(channel, angle)

    def save_calibration(self) -> dict:
        with self._lock:
            data = config.read_calibration()
            data["servo_home"] = {str(k): round(v, 1) for k, v in self.home.items()}
            config.save_calibration(data)
            return data

    def reset_calibration(self) -> None:
        with self._lock:
            for channel in self.home:
                self.home[channel] = 90
            self.snap_home()
            self.save_calibration()

    # -- state -------------------------------------------------------------
    def angles(self) -> dict:
        with self._lock:
            return {config.SERVO_NAMES.get(ch, str(ch)): round(v, 1) for ch, v in self.angle.items()}

    def home_angles(self) -> dict:
        with self._lock:
            return {str(ch): round(v, 1) for ch, v in self.home.items()}

    def get_angle(self, channel: int) -> float:
        return self.angle.get(channel, 90.0)

    # -- loop --------------------------------------------------------------
    def run(self) -> None:
        previous = time.monotonic()
        while self._running:
            now = time.monotonic()
            dt = min(0.1, now - previous)
            previous = now
            with self._lock:
                for channel in list(self.angle):
                    velocity = self.jog_velocity[channel]
                    if velocity:
                        new = self._clamp(channel, self.angle[channel] + velocity * dt)
                        self.target[channel] = new
                    else:
                        goal = self.target[channel]
                        current = self.angle[channel]
                        if abs(goal - current) < 0.05:
                            continue
                        step = self.speed[channel] * dt
                        new = current + step if goal > current else current - step
                        if (goal - current) * (goal - new) <= 0:
                            new = goal
                    if abs(new - self.angle[channel]) >= 0.05:
                        self.angle[channel] = new
                        self._write(channel, new)
            time.sleep(_TICK)

    def shutdown(self) -> None:
        self._running = False


_controller: ServoController | None = None
_lock = threading.Lock()


def controller() -> ServoController:
    global _controller
    if _controller is None:
        with _lock:
            if _controller is None:
                config.load_calibration()
                ctrl = ServoController()
                ctrl.snap_home()
                ctrl.start()
                _controller = ctrl
    return _controller
