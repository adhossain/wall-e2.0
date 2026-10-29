"""Tiny PID and 1-D Kalman helpers used by the vision trackers."""

from __future__ import annotations

import time


class PID:
    def __init__(self, kp: float = 0.5, ki: float = 0.0, kd: float = 0.0,
                 output_limit: float = 100.0) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd
        self.output_limit = output_limit
        self._integral = 0.0
        self._previous_error = 0.0
        self._previous_time = time.monotonic()

    def reset(self) -> None:
        self._integral = 0.0
        self._previous_error = 0.0
        self._previous_time = time.monotonic()

    def update(self, error: float) -> float:
        now = time.monotonic()
        dt = max(1e-3, now - self._previous_time)
        self._previous_time = now

        self._integral += error * dt
        limit = self.output_limit / max(self.ki, 1e-6)
        self._integral = max(-limit, min(limit, self._integral))
        derivative = (error - self._previous_error) / dt
        self._previous_error = error

        output = self.kp * error + self.ki * self._integral + self.kd * derivative
        return max(-self.output_limit, min(self.output_limit, output))


class Kalman1D:
    """Scalar Kalman filter -- smooths the jittery centroid from OpenCV."""

    def __init__(self, process_noise: float = 0.01, measurement_noise: float = 0.1) -> None:
        self.q = process_noise
        self.r = measurement_noise
        self.estimate = 0.0
        self.error = 1.0
        self._primed = False

    def update(self, measurement: float) -> float:
        if not self._primed:
            self.estimate = measurement
            self._primed = True
            return measurement
        self.error += self.q
        gain = self.error / (self.error + self.r)
        self.estimate += gain * (measurement - self.estimate)
        self.error *= (1 - gain)
        return self.estimate
