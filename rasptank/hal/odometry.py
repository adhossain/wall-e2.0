"""
Fused odometry: encoders for distance, gyro for heading.

Why not the encoders for both. A tracked robot turns by skidding, so the
difference between the tracks says little about how far it actually turned.
On this chassis it's worse: the drift is mechanical track misalignment, which
the encoders cannot see at all -- a misaligned track rotates the right amount
and still pushes the robot sideways. The gyro measures the rotation itself.

What the encoders are good for is distance travelled, so the fused pose uses
the mean of the two tracks for that.

Pose convention (ROS): x forward, y left, theta counter-clockwise radians,
all relative to where the robot was when odometry started or was reset.
Positive gyro Z is a leftward (counter-clockwise) turn on this robot, which
the yaw-rate drive loop confirmed; IMU_GYRO_SIGN (hal/imu.py) flips it if ever
remounted.

A short history is kept so the map recorder can ask where the robot was at
any recent instant, since a lidar rotation takes ~100 ms and the robot moves
during it.
"""

from __future__ import annotations

import bisect
import logging
import math
import threading
import time
from collections import deque

from . import encoders, imu
from .. import config

log = logging.getLogger(__name__)


class Odometry(threading.Thread):
    daemon = True

    def __init__(self) -> None:
        super().__init__(name="odometry")
        self._lock = threading.Lock()
        self._running = True
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.distance_m = 0.0            # total path length, for sanity checks
        self._last_mean: float | None = None
        self._history: deque = deque(maxlen=int(config.ODOM_HISTORY_S * config.ODOM_RATE_HZ))
        self.available = False
        self.fault = "not started"

    # -- public ------------------------------------------------------------
    def pose(self) -> tuple[float, float, float]:
        with self._lock:
            return self.x, self.y, self.theta

    def pose_at(self, t: float) -> tuple[float, float, float] | None:
        """Pose at monotonic time t, interpolated from history, or None if
        t is outside what is kept."""
        with self._lock:
            history = list(self._history)
        if not history or t < history[0][0] or t > history[-1][0] + 0.1:
            return None
        times = [h[0] for h in history]
        i = bisect.bisect_left(times, t)
        if i >= len(history):
            return history[-1][1:4]
        if i == 0:
            return history[0][1:4]
        t0, x0, y0, th0 = history[i - 1][:4]
        t1, x1, y1, th1 = history[i][:4]
        f = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        dth = (th1 - th0 + math.pi) % (2 * math.pi) - math.pi
        return x0 + f * (x1 - x0), y0 + f * (y1 - y0), th0 + f * dth

    def reset(self) -> None:
        with self._lock:
            self.x = self.y = self.theta = 0.0
            self.distance_m = 0.0
            self._history.clear()

    def raw(self) -> dict:
        """The inputs, unfused, for logging: cumulative track distances,
        gyro rate and tilt. The laptop can re-fuse them however it likes."""
        enc = encoders.device()
        sensor = imu.imu()
        left, right = enc.distance() if enc.available else (0.0, 0.0)
        return {
            "dl": round(left, 5),
            "dr": round(right, 5),
            "gz": round(sensor.gyro[2], 3) if sensor.available else None,
            "pitch": round(sensor.pitch, 2) if sensor.available else None,
            "roll": round(sensor.roll, 2) if sensor.available else None,
        }

    def status(self) -> dict:
        x, y, th = self.pose()
        return {
            "available": self.available,
            "fault": "" if self.available else self.fault,
            "x": round(x, 3),
            "y": round(y, 3),
            "heading_deg": round(math.degrees(th), 1),
            "distance_m": round(self.distance_m, 2),
        }

    # -- loop --------------------------------------------------------------
    def run(self) -> None:
        enc = encoders.device()
        sensor = imu.imu()
        if not enc.available:
            self.fault = "encoders unavailable"
            log.warning("odometry disabled: %s", self.fault)
            return
        if not sensor.available:
            self.fault = "IMU unavailable -- heading needs the gyro"
            log.warning("odometry disabled: %s", self.fault)
            return
        self.available = True
        self.fault = ""
        period = 1.0 / config.ODOM_RATE_HZ
        previous = time.monotonic()
        while self._running:
            time.sleep(period)
            now = time.monotonic()
            dt = min(0.2, now - previous)
            previous = now

            left, right = enc.distance()
            mean = (left + right) / 2.0
            rate = math.radians(sensor.gyro[2])   # sign already applied in imu.py
            if abs(sensor.gyro[2]) < config.ODOM_GYRO_DEADBAND:
                rate = 0.0                   # stops slow drift while parked

            with self._lock:
                step = 0.0 if self._last_mean is None else mean - self._last_mean
                self._last_mean = mean
                mid = self.theta + rate * dt / 2.0
                self.x += step * math.cos(mid)
                self.y += step * math.sin(mid)
                self.theta = (self.theta + rate * dt + math.pi) % (2 * math.pi) - math.pi
                self.distance_m += abs(step)
                self._history.append((now, self.x, self.y, self.theta))

    def shutdown(self) -> None:
        self._running = False


_device: Odometry | None = None
_device_lock = threading.Lock()


def device() -> Odometry:
    global _device
    with _device_lock:
        if _device is None:
            item = Odometry()
            item.start()
            _device = item
    return _device


def shutdown() -> None:
    global _device
    with _device_lock:
        if _device is not None:
            _device.shutdown()
            _device = None
