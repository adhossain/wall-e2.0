"""
The ESP32 sensor board, over the Pi's UART (/dev/ttyS0). This node owns the
port; everything the board measures comes out as ordinary topics.

    /range/front, /range/rear, /range/head   sensor_msgs/Range, the three VL53L1X
    /esp32/encoders                           std_msgs/Int32MultiArray [left, right,
                                              bad_left, bad_right], 100 Hz -> base node
    /esp32/cliff_v                            std_msgs/Float32, ADS1115 A2, 100 Hz -> power node
    /esp32/analog                             std_msgs/Float32MultiArray, ADS1115 A0-A3 pin
                                              volts (NaN = not sampled), 4 Hz -> power node
    /sonar/status                             the old sonar node's status, so the web UI and
                                              behaviours read the bumper ToFs unchanged
    /esp32/oled  (in)                         std_msgs/UInt8MultiArray, 1024-byte framebuffer
    /esp32/oled_power (in)                    std_msgs/Bool

The firmware and frame format: firmware/esp32/walle/walle.ino and
drivers/esp32_link.py. Wiring: docs/esp32-pinout.md.

What goes on a Range topic follows the sonar node's conventions, which the
guards rely on:
    a distance   valid reading (median of the last three)
    +inf         no target in range (VL53L1X signal/sigma/out-of-bounds status)
    NaN          not trustworthy: sensor missing, silent, or a hardware fault
"""

from __future__ import annotations

import math
import time

from rclpy.node import Node
from sensor_msgs.msg import Range
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32MultiArray, String, UInt8MultiArray

from .drivers.esp32_link import TOF_TIMEOUT, Link, encode, oled_frames
from .node_util import (ERROR, LATCHED, OK, SENSOR, WARN, StatusPublisher, declare, dumps, run,
                        watch_power_mode)

DEFAULTS = {
    "port": "/dev/ttyS0",
    "baud": 115200,
    "link_stale_s": 0.5,
    "tof.max_m": 4.0,
    "tof.min_m": 0.04,
    "tof.field_of_view_deg": 27.0,
    "tof.stale_s": 0.5,
    "tof.front_frame": "front_sonar",
    "tof.rear_frame": "rear_sonar",
    "tof.head_frame": "head_tof",
    "sleep_rate_hz": 5.0,
    "status_hz": 2.0,
}

# VL53L1X range status (Pololu library): which ones carry a distance, and
# which mean "nothing there" rather than "broken".
VALID = {0, 3, 6}            # valid / min-range clipped / no wrap check
NO_TARGET = {1, 2, 4, 7}     # sigma fail / signal fail / out of bounds / wrap target


class Tof:
    def __init__(self, name: str) -> None:
        self.name = name
        self.present = None          # from the board's info frame
        self.recent: list[float] = []
        self.value = math.nan
        self.fault = "no reading yet"
        self.updated_at = 0.0
        self.readings = 0

    def reading(self, mm: int, status: int) -> float:
        self.updated_at = time.monotonic()
        self.readings += 1
        if status in VALID:
            self.recent.append(mm / 1000.0)
            del self.recent[:-3]
            self.value = sorted(self.recent)[len(self.recent) // 2]
            self.fault = ""
        elif status in NO_TARGET:
            self.recent.clear()
            self.value = math.inf
            self.fault = "no echo -- nothing in range"
        else:
            self.recent.clear()
            self.value = math.nan
            self.fault = "read timeout" if status == TOF_TIMEOUT else f"sensor fault (status {status})"
        return self.value

    def stale(self, limit: float) -> bool:
        return time.monotonic() - self.updated_at > limit

    def status(self) -> dict:
        healthy = not self.fault and math.isfinite(self.value)
        distance = self.value * 100.0 if math.isfinite(self.value) else None
        return {"healthy": healthy, "fault": self.fault, "distance": distance,
                "age": round(time.monotonic() - self.updated_at, 2) if self.updated_at else None}


class Esp32Node(Node):
    def __init__(self) -> None:
        super().__init__("esp32")
        self.p = declare(self, DEFAULTS)
        self.tofs = {name: Tof(name) for name in ("front", "rear", "head")}
        self.range_pubs = {name: self.create_publisher(Range, f"/range/{name}", SENSOR)
                           for name in self.tofs}
        self.enc_pub = self.create_publisher(Int32MultiArray, "/esp32/encoders", SENSOR)
        self.cliff_pub = self.create_publisher(Float32, "/esp32/cliff_v", 50)
        self.analog_pub = self.create_publisher(Float32MultiArray, "/esp32/analog", 10)
        self.sonar_status_pub = self.create_publisher(String, "/sonar/status", LATCHED)
        self.status = StatusPublisher(self, f"ESP32 sensor board on {self.p.port}")

        self.info = None
        self.bad = (0, 0)
        self.sample = None
        self.analog = {}
        self.sleeping = False
        self._last_fast = 0.0
        self._oled_last: bytes | None = None
        self._oled_refresh = 0.0
        self._rates = {"S": 0, "T": 0}
        self._rate_mark = (time.monotonic(), dict(self._rates))
        self.rates = {"S": 0.0, "T": 0.0}

        self.create_subscription(UInt8MultiArray, "/esp32/oled", self._on_oled, 2)
        self.create_subscription(Bool, "/esp32/oled_power", self._on_oled_power, 2)
        watch_power_mode(self, self._on_power)
        self.link = Link(self.p.port, self.p.baud, self._on_event)
        self.create_timer(0.1, self._watch)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _on_power(self, sleeping: bool) -> None:
        self.sleeping = sleeping

    # -- frames from the board (link thread) ------------------------------------
    def _on_event(self, kind: str, value) -> None:
        if kind == "sample":
            self._rates["S"] += 1
            self.sample = value
            now = time.monotonic()
            if self.sleeping and now - self._last_fast < 1.0 / self.p.sleep_rate_hz:
                return
            self._last_fast = now
            self.enc_pub.publish(Int32MultiArray(data=[value.left, value.right, *self.bad]))
            if value.cliff_v is not None:
                self.cliff_pub.publish(Float32(data=float(value.cliff_v)))
        elif kind == "tof":
            self._rates["T"] += 1
            name, mm, status = value
            tof = self.tofs[name]
            self._publish_range(name, tof.reading(mm, status))
        elif kind == "analog":
            self.analog = value
            data = [value.get(ch) for ch in range(4)]
            self.analog_pub.publish(Float32MultiArray(
                data=[math.nan if v is None else float(v) for v in data]))
        elif kind == "info":
            self.info = value
            self.bad = (value.bad_left, value.bad_right)
            for name in self.tofs:
                self.tofs[name].present = value.devices.get(f"tof_{name}")

    def _publish_range(self, name: str, value: float) -> None:
        msg = Range()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = getattr(self.p, f"tof_{name}_frame")
        msg.radiation_type = Range.INFRARED
        msg.field_of_view = math.radians(self.p.tof_field_of_view_deg)
        msg.min_range = float(self.p.tof_min_m)
        msg.max_range = float(self.p.tof_max_m)
        msg.range = float(value)
        self.range_pubs[name].publish(msg)

    # -- watchdog: a silent sensor must read as NaN, not as its last value ------
    def _watch(self) -> None:
        link_up = time.monotonic() - self.link.last_frame < self.p.link_stale_s
        for name, tof in self.tofs.items():
            if tof.updated_at and not tof.stale(self.p.tof_stale_s):
                continue
            if not link_up:
                tof.fault = f"ESP32 link silent ({self.link.error or 'no frames'})"
            elif tof.present is False:
                tof.fault = "not responding -- the ESP32 keeps trying to restart it"
            elif tof.updated_at:
                tof.fault = "sensor not responding"
            tof.value = math.nan
            tof.recent.clear()
            self._publish_range(name, math.nan)
        now = time.monotonic()
        if self._oled_last is not None and now - self._oled_refresh > 10.0:
            # Full redraw now and then: the board may have restarted and lost it.
            self._send_oled(self._oled_last, None)

    # -- OLED -------------------------------------------------------------------
    def _on_oled(self, msg: UInt8MultiArray) -> None:
        buffer = bytes(msg.data)
        if len(buffer) != 1024:
            self.get_logger().warning(f"OLED frame of {len(buffer)} bytes ignored (need 1024)")
            return
        self._send_oled(buffer, self._oled_last)

    def _send_oled(self, buffer: bytes, previous: bytes | None) -> None:
        for frame in oled_frames(buffer, previous):
            self.link.write(frame)
        if previous is None:
            self._oled_refresh = time.monotonic()
        self._oled_last = buffer

    def _on_oled_power(self, msg: Bool) -> None:
        self.link.write(encode(f"O,{1 if msg.data else 0}"))

    # -- status -----------------------------------------------------------------
    def _publish_status(self) -> None:
        now = time.monotonic()
        mark, counts = self._rate_mark
        if now - mark >= 2.0:
            self.rates = {k: round((self._rates[k] - counts[k]) / (now - mark), 1) for k in self._rates}
            self._rate_mark = (now, dict(self._rates))
        age = now - self.link.last_frame if self.link.last_frame else None
        link_up = age is not None and age < self.p.link_stale_s
        sides = {name: tof.status() for name, tof in self.tofs.items()}
        sonar = dict(sides["front"])                 # flat keys, as the old UI reads
        sonar.update({"front": sides["front"], "rear": sides["rear"], "head": sides["head"],
                      "source": "esp32 VL53L1X"})
        self.sonar_status_pub.publish(String(data=dumps(sonar)))

        info = self.info
        parser = self.link.parser
        status = {
            "port": self.p.port, "connected": self.link.connected, "link_up": link_up,
            "error": self.link.error, "last_frame_age": None if age is None else round(age, 2),
            "firmware": info.firmware if info else None,
            "uptime_s": info.uptime_s if info else None,
            "devices": info.devices if info else {},
            "rates_hz": self.rates, "restarts": parser.restarts,
            "bad_frames": parser.bad_frames, "board_rx_bad": info.rx_bad if info else None,
            "tof_restarts": info.tof_restarts if info else None,
            "encoders": {"left": self.sample.left if self.sample else None,
                         "right": self.sample.right if self.sample else None,
                         "bad": {"left": self.bad[0], "right": self.bad[1]}},
            "cliff_v": self.sample.cliff_v if self.sample else None,
            "analog_v": {str(k): v for k, v in self.analog.items()},
            "tof": sides,
        }
        missing = [name for name, ok in (info.devices.items() if info else []) if not ok]
        if not link_up:
            level, message = ERROR, f"no frames from the ESP32 ({self.link.error or 'silent'})"
        elif missing:
            level, message = WARN, "not found: " + ", ".join(missing)
        else:
            level, message = OK, f"fw {info.firmware}, up {info.uptime_s} s" if info else "ok"
        self.status.publish(status, level, message)

    def shutdown(self) -> None:
        self.link.close()


def main(args=None) -> None:
    run(Esp32Node, args)


if __name__ == "__main__":
    main()
