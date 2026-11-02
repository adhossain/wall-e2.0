"""
Front and rear HC-SR04 -> /range/front, /range/rear (sensor_msgs/Range).

One thread rings the sensors in turn and publishes every reading, so the
base node's guard always has the latest. Reading on demand is slow, and a
behaviour that ranges on demand drives blind for that whole time.

Front and rear are interleaved, not fired together: both work at 40 kHz and
hear each other's bursts. A 30 ms gap gave 0.1-0.2 cm of spread on the
tank (re-check on this chassis: T-093l).

What goes on the topic -- the Range message's own conventions:
    a distance      healthy sensor, median of the last three readings
    +inf            "no echo": pinned at max range for pinned_limit reads.
                    Open floor looks exactly like this, so the guard does
                    NOT block on it (a dead HC-SR04 also looks like this,
                    which is why the lidar backs it up).
    NaN             not trustworthy: silent sensor, or recovering. The
                    guard blocks that direction unless the lidar can see.

Recovery is slower than faulting on purpose: trusting a sensor again after
one valid echo made it flap between faulty and healthy about once a second
in open space, and would let a dead one be declared healthy on one stray
reflection -- the failure that drove the robot into walls.

Mounting (measured 2026-10-28, must be re-checked after the remount): front
13 cm up, rear 12 cm, both horizontal. The 15 deg cone reaches the floor at
height x 7.6, ~1 m -- 4-5x further than the guard ever looks -- so floor
strike is a non-issue. Nothing below ~12 cm is visible to either.
"""

from __future__ import annotations

import math
import threading
import time

from sensor_msgs.msg import Range
from rclpy.node import Node

from .drivers.hcsr04 import Ultrasonic
from .node_util import ERROR, OK, SENSOR, WARN, StatusPublisher, declare, run, watch_power_mode

DEFAULTS = {
    "front.trigger": 23,
    "front.echo": 24,
    "rear.enabled": True,
    "rear.trigger": 5,
    "rear.echo": 6,
    "max_m": 2.0,
    "min_m": 0.02,
    "field_of_view_deg": 15.0,
    "interleave_s": 0.03,
    "pinned_limit": 40,
    "recovery_reads": 5,
    "silent_limit": 20,
    "status_hz": 2.0,
}

FAULT_SILENT = "sensor not responding"


class Channel:
    """Per-sensor health. Each keeps its own counters: sharing them would
    let a healthy front sensor mask a dead rear one."""

    def __init__(self, sensor: Ultrasonic, pinned_limit: int, recovery_reads: int,
                 silent_limit: int) -> None:
        self.sensor = sensor
        self.name = sensor.name
        self.pinned_limit = pinned_limit
        self.recovery_reads = recovery_reads
        self.silent_limit = silent_limit
        self.distance: float | None = None
        self.updated_at = 0.0
        self.healthy = False
        self.fault = sensor.error or "no reading yet"
        self._pinned = 0
        self._good = 0
        self._misses = 0
        self._recent: list[float] = []

    def poll(self, log) -> float:
        """One reading; returns what to publish, in metres (inf / nan)."""
        reading = self.sensor.distance_cm()
        if reading is None:
            self._misses += 1
            if self._misses > self.silent_limit:
                self.healthy = False
                self.fault = FAULT_SILENT
            return self.value()
        self._misses = 0

        if reading >= self.sensor.max_cm - 1.0:
            self._pinned += 1
            self._good = 0
            if self._pinned >= self.pinned_limit:
                if self.healthy:
                    log.warning(f"{self.name} ultrasonic pinned at max range for "
                                f"{self._pinned} reads; treating it as no echo")
                self.healthy = False
                # Open space and a dead sensor both read as max range: say both.
                self.fault = (f"no echo -- nothing within {self.sensor.max_cm / 100:.0f} m, "
                              f"or check the {self.name} HC-SR04 wiring "
                              f"(Trig=GPIO{self.sensor.trigger}, Echo=GPIO{self.sensor.echo})")
        else:
            self._pinned = 0
            self._good += 1
            if not self.healthy and self._good >= self.recovery_reads:
                log.info(f"{self.name} ultrasonic responding after {self._good} good reads")
                self.healthy = True
            if self.healthy:
                self.fault = ""

        self._recent.append(reading)
        if len(self._recent) > 3:
            self._recent.pop(0)
        self.distance = sorted(self._recent)[len(self._recent) // 2]
        self.updated_at = time.monotonic()
        return self.value()

    def value(self) -> float:
        if self.healthy and self.distance is not None:
            return self.distance / 100.0
        if self.fault.startswith("no echo"):
            return math.inf
        return math.nan

    def status(self) -> dict:
        return {"healthy": self.healthy,
                "fault": "" if self.healthy else self.fault,
                "distance": self.distance if self.healthy else None,
                "age": round(time.monotonic() - self.updated_at, 2) if self.updated_at else None}


class SonarNode(Node):
    def __init__(self) -> None:
        super().__init__("sonar")
        self.p = declare(self, DEFAULTS)
        self.channels: list[Channel] = []
        self.publishers_ = {}
        for which in ("front", "rear"):
            if which == "rear" and not self.p.rear_enabled:
                continue
            sensor = Ultrasonic(which, getattr(self.p, f"{which}_trigger"),
                                getattr(self.p, f"{which}_echo"), self.p.max_m)
            if not sensor.available:
                self.get_logger().warning(f"{which} ultrasonic unavailable: {sensor.error}")
            self.channels.append(Channel(sensor, self.p.pinned_limit, self.p.recovery_reads,
                                         self.p.silent_limit))
            self.publishers_[which] = self.create_publisher(Range, f"/range/{which}", SENSOR)
        self.status = StatusPublisher(self, "HC-SR04 front/rear")
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)
        self._running = True
        self.sleeping = False
        watch_power_mode(self, self._on_power)
        threading.Thread(target=self._loop, name="ranger", daemon=True).start()

    def _on_power(self, sleeping: bool) -> None:
        """Asleep: no pings. Awake: start from fresh readings, not a median
        that includes minutes-old ones."""
        if not sleeping:
            for channel in self.channels:
                channel._recent.clear()
        self.sleeping = sleeping

    def _publish(self, channel: Channel, value: float) -> None:
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = f"{channel.name}_sonar"
        msg.radiation_type = Range.ULTRASOUND
        msg.field_of_view = math.radians(self.p.field_of_view_deg)
        msg.min_range = float(self.p.min_m)
        msg.max_range = float(self.p.max_m)
        msg.range = float(value)
        self.publishers_[channel.name].publish(msg)

    def _loop(self) -> None:
        live = [c for c in self.channels if c.sensor.available]
        while self._running:
            if self.sleeping:
                time.sleep(0.2)
                continue
            if not live:
                # Keep saying "cannot see" so the guard's view never goes stale
                # into something that looks like a sensor merely restarting.
                for channel in self.channels:
                    self._publish(channel, math.nan)
                time.sleep(0.5)
                continue
            for channel in live:
                if not self._running:
                    break
                self._publish(channel, channel.poll(self.get_logger()))
                time.sleep(self.p.interleave_s)

    def _publish_status(self) -> None:
        sides = {c.name: c.status() for c in self.channels}
        front = sides.get("front", {"healthy": False, "fault": "not fitted",
                                    "distance": None, "age": None})
        status = dict(front)                     # flat keys, as the old UI reads
        status["front"] = front
        status["rear"] = sides.get("rear", {"healthy": False, "fault": "not fitted",
                                            "distance": None, "age": None})
        faults = [f"{name}: {s['fault']}" for name, s in sides.items() if not s["healthy"]]
        if not any(c.sensor.available for c in self.channels):
            level = ERROR
        else:
            level = WARN if faults else OK
        self.status.publish(status, level, "; ".join(faults) or "ok")

    def shutdown(self) -> None:
        self._running = False
        for channel in self.channels:
            channel.sensor.close()


def main(args=None) -> None:
    run(SonarNode, args)


if __name__ == "__main__":
    main()
