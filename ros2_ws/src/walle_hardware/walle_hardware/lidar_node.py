"""
RPLIDAR C1 -> /scan (sensor_msgs/LaserScan, frame "laser").

Uses the old firmware's own C1 driver, proven on this unit. rplidar_ros
(apt: ros-jazzy-rplidar-ros) also works -- launch with lidar_driver:=rplidar
-- but it has its own idea of which way the laser frame faces, so the
forward offset in the URDF has to be re-measured for whichever is used.

Conventions: the C1 reports clockwise degrees from its zero mark; ROS wants
counter-clockwise radians. So a C1 angle a becomes -a, and the scan is
binned into `bins` equal steps from -pi. A fixed beam count is what
slam_toolbox expects; empty bins are +inf (no return). The nearest return
in a bin wins, which is the conservative choice for the collision guard.

Points on the robot itself are KEPT here (range_min is tiny), because the
self-mask tool needs to see them. scan_filter removes them and publishes
/scan_filtered, which is what the guards and behaviours use.

Asleep, the driver stops the scan and sends "motor speed 0", but this C1
ignores that and keeps spinning while it has 5 V. So with usb_power_off set,
the node also switches the Pi 4's USB-A port power off (uhubctl, via the
walle-power sudoers rule) and back on at wake; the driver then finds the
lidar again once it re-enumerates. The four USB-A ports are ganged: the
ESP32's USB (flashing only -- it runs on the UART and HAT power) goes off
too. Hub 3, the USB-C port of the Pi Zero audio link, is never touched.

The forward offset is NOT applied here. It is the yaw of the laser frame in
the URDF (T-004), so every consumer gets it through TF.
"""

from __future__ import annotations

import math
import subprocess
import threading
import time

from rclpy.duration import Duration
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .drivers.rplidar_c1 import Lidar
from .node_util import ERROR, OK, SENSOR, WARN, StatusPublisher, declare, run, watch_power_mode

DEFAULTS = {
    "port": "",                 # blank: first /dev/serial/by-id/* or /dev/ttyUSB*
    "frame_id": "laser",
    "bins": 720,
    "range_min": 0.02,
    "range_max": 12.0,          # C1 spec: 12 m on white, ~6 m on black
    "blind_window": 20,         # rotations (~2 s) used to judge blind sectors
    "status_hz": 1.0,
    "usb_power_off": False,     # cut USB-A power while asleep (see above)
    "usb_hubs": "2,1-1",        # uhubctl -l targets: Pi 4 USB3 + USB2 (VL805)
}


class UsbPower:
    """Switches the USB-A ports with uhubctl. Never raises: a failure is
    kept in .error and the lidar just keeps spinning, as before."""

    def __init__(self, hubs: str, logger) -> None:
        self.hubs = [h.strip() for h in hubs.split(",") if h.strip()]
        self.log = logger
        self.on = None
        self.error = ""

    def set(self, on: bool) -> bool:
        action = "on" if on else "off"
        errors = []
        for hub in (reversed(self.hubs) if on else self.hubs):
            try:
                done = subprocess.run(["sudo", "-n", "/usr/sbin/uhubctl", "-l", hub, "-a", action],
                                      capture_output=True, text=True, timeout=10)
                if done.returncode != 0:
                    errors.append(f"hub {hub}: {(done.stderr or done.stdout).strip()[-120:]}")
            except Exception as exc:          # noqa: BLE001
                errors.append(f"hub {hub}: {exc}")
        self.error = "; ".join(errors)
        if self.error:
            self.log.warning(f"USB power {action}: {self.error}")
        else:
            self.on = on
            self.log.info(f"USB-A power {action}")
        return not self.error


class LidarNode(Node):
    def __init__(self) -> None:
        super().__init__("lidar")
        self.p = declare(self, DEFAULTS)
        self.pub = self.create_publisher(LaserScan, "/scan", SENSOR)
        self.status = StatusPublisher(self, "RPLIDAR C1")
        self._lock = threading.Lock()
        self._stamps: list[float] = []
        self._coverage: list[set[int]] = []
        self.rotations = 0
        self.points = 0
        self.usb = UsbPower(self.p.usb_hubs, self.get_logger()) if self.p.usb_power_off else None
        if self.usb:
            self.usb.set(True)          # a restart while asleep may have left them off
        self._power_lock = threading.Lock()
        self.driver = Lidar(self._on_rotation, self.p.port)
        self.driver.start()
        watch_power_mode(self, self._on_power)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _on_power(self, sleeping: bool) -> None:
        if self.usb is None:
            self.driver.pause() if sleeping else self.driver.resume()
            return
        # uhubctl takes a second or two: keep it off the executor thread.
        threading.Thread(target=self._switch, args=(sleeping,), daemon=True).start()

    def _switch(self, sleeping: bool) -> None:
        with self._power_lock:
            if sleeping:
                self.driver.pause()
                deadline = time.monotonic() + 3.0      # let it close the port cleanly
                while self.driver._ser is not None and time.monotonic() < deadline:
                    time.sleep(0.05)
                self.usb.set(False)
            else:
                self.usb.set(True)
                self.driver.resume()

    def _on_rotation(self, t_start: float, t_end: float, samples: list) -> None:
        bins = self.p.bins
        increment = 2.0 * math.pi / bins
        ranges = [math.inf] * bins
        intensities = [0.0] * bins
        maximum_mm = self.p.range_max * 1000.0
        seen = set()
        count = 0
        for angle, mm, quality in samples:
            if quality <= 0 or mm <= 0 or mm > maximum_mm:
                continue
            seen.add(int(angle) % 360)
            theta = math.radians(-angle)
            index = int(((theta + math.pi) % (2.0 * math.pi)) / increment) % bins
            metres = mm / 1000.0
            if metres < ranges[index]:
                ranges[index] = metres
                intensities[index] = float(quality)
            count += 1

        now_mono = time.monotonic()
        msg = LaserScan()
        age = Duration(nanoseconds=int(max(0.0, now_mono - t_start) * 1e9))
        msg.header.stamp = (self.get_clock().now() - age).to_msg()
        msg.header.frame_id = self.p.frame_id
        msg.angle_min = -math.pi
        msg.angle_max = math.pi - increment
        msg.angle_increment = increment
        msg.scan_time = max(0.0, t_end - t_start)
        msg.time_increment = msg.scan_time / bins
        msg.range_min = float(self.p.range_min)
        msg.range_max = float(self.p.range_max)
        msg.ranges = ranges
        msg.intensities = intensities
        self.pub.publish(msg)

        with self._lock:
            self.rotations += 1
            self.points = count
            self._stamps.append(t_end)
            if len(self._stamps) > 30:
                self._stamps.pop(0)
            self._coverage.append(seen)
            if len(self._coverage) > self.p.blind_window:
                self._coverage.pop(0)

    def rate_hz(self) -> float:
        stamps = list(self._stamps)
        if len(stamps) < 2 or stamps[-1] <= stamps[0]:
            return 0.0
        return (len(stamps) - 1) / (stamps[-1] - stamps[0])

    def blind_sectors(self) -> list[list[int]]:
        """[[start, end, width], ...] in C1 degrees: arcs with no returns at
        all over the last blind_window rotations, e.g. behind the mast."""
        with self._lock:
            rotations = list(self._coverage)
        if not rotations:
            return []
        seen = [False] * 360
        for angles in rotations:
            for a in angles:
                seen[a] = True
        if not any(seen):
            return [[0, 359, 360]]
        blind, start = [], None
        doubled = seen + seen
        for i in range(720):
            if not doubled[i] and start is None:
                start = i
            elif doubled[i] and start is not None:
                if start < 360 and i - start >= 3:
                    blind.append([start % 360, (i - 1) % 360, i - start])
                start = None
        return blind

    def _publish_status(self) -> None:
        fresh = bool(self._stamps) and time.monotonic() - self._stamps[-1] < 0.5
        status = {
            "enabled": True,
            "available": self.driver.available,
            "fault": "" if self.driver.available else self.driver.fault,
            "port": self.driver.port,
            "rate_hz": round(self.rate_hz(), 1) if fresh else 0.0,
            "points": self.points,
            "fresh": fresh,
            "rotations": self.rotations,
            "resyncs": self.driver.resyncs,
            "info": self.driver.info,
            "blind": self.blind_sectors(),
            "usb_power": None if self.usb is None else
            {"on": self.usb.on, "error": self.usb.error},
        }
        if not self.driver.available:
            level = ERROR
        else:
            level = OK if fresh else WARN
        self.status.publish(status, level, status["fault"] or f"{status['rate_hz']} Hz")

    def shutdown(self) -> None:
        self.driver.shutdown()
        if self.usb and self.usb.on is False:
            self.usb.set(True)          # never leave the ports dead behind us


def main(args=None) -> None:
    run(LidarNode, args)


if __name__ == "__main__":
    main()
