"""
The ESP32 sensor board, over the Pi's UART (/dev/ttyS0). This node owns the
port; everything the board measures comes out as ordinary topics.

    /range/front, /range/rear, /range/head   sensor_msgs/Range, the three VL53L1X
    /esp32/encoders                           std_msgs/Int32MultiArray [left, right,
                                              bad_left, bad_right], 100 Hz -> base node
    /esp32/cliff_v                            std_msgs/Float32, ADS1115 A2, 100 Hz -> power node
    /esp32/analog                             std_msgs/Float32MultiArray, ADS1115 A0-A3 pin
                                              volts (NaN = not sampled), 4 Hz -> power node
    /esp32/charger                            std_msgs/Float32MultiArray [amps into the battery,
                                              volts at VIN-], INA219 in the charger line, 10 Hz
    /esp32/battery                            std_msgs/Float32MultiArray [amps into the battery
                                              (+ charging, - robot drawing), pack volts, amp-hours
                                              into the battery since the ESP32 started], battery
                                              INA219 (fw 8), 10 Hz -> power node
    /esp32/cliff_rear_v                       std_msgs/Float32, ADS1115 A1 (rear cliff), 100 Hz
    /radar/targets                            std_msgs/String, JSON, ~10 Hz: HLK-LD2450 people
                                              [{x_m, y_m, distance_m, bearing_deg, speed_mps}],
                                              robot frame (x ahead, y left), bearing + = left.
                                              With the radar on the camera head (radar.on_head)
                                              the live pan/tilt from /joint_states is applied;
                                              while the head turns faster than
                                              radar.head_moving_dps, speeds are null (the
                                              whole room seems to slide) and head_moving is true.
    /huskylens/power (in)                     std_msgs/Bool: HuskyLens power switch (GPIO18).
                                              It is also switched off while the robot sleeps.
    /sonar/status                             the old sonar node's status, so the web UI and
                                              behaviours read the bumper ToFs unchanged
    /huskylens/results                        std_msgs/String, JSON, ~10 Hz: mode, learned
                                              count, objects [{kind, id, name, x, y, w, h}] in
                                              the HuskyLens's 320x240 picture
    /huskylens/command (in)                   std_msgs/String: "mode face|tracking|objects|line|
                                              colour|tag|classify", "learn <id> [name]",
                                              "name <id> <name>", "forget"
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

import json
import math
import time

from rclpy.node import Node
from sensor_msgs.msg import JointState, Range
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32MultiArray, String, UInt8MultiArray

from .calibration import config_dir
from .drivers.esp32_link import HUSKY_MODES, TOF_TIMEOUT, Link, encode, oled_frames
from .node_util import (ERROR, LATCHED, OK, SENSOR, WARN, StatusPublisher, declare, dumps, run,
                        slow_when_asleep, watch_power_mode)

DEFAULTS = {
    "port": "/dev/ttyS0",
    "baud": 115200,
    "link_stale_s": 0.5,
    # Asleep, the board is put in quiet mode (slower frames, see the firmware),
    # so the "silent" limits are relaxed to match -- asleep only.
    "sleep_link_stale_s": 1.5,
    "sleep_tof_stale_s": 2.0,
    "quiet_when_asleep": True,
    "ina219.shunt_ohms": 0.1,        # the module's stock R100
    "ina219.sign": 1.0,              # -1 if charging reads negative as wired
    "ina219.offset_a": 0.0,          # zero offset, measured with the charger unplugged
    # Battery INA219 (fw 8, bus 1): stands in for the LTC2944. Shunt R005 in the main
    # battery wire; sign +1 if a charging current reads positive as wired.
    "battery.shunt_ohms": 0.005,
    "battery.sign": 1.0,
    "battery.offset_a": 0.0,         # zero offset (amps, after the sign), robot off
    # LTC2944 battery gauge (fw 11): replaces the battery INA219 (bus 1, 2026-12-27). When
    # its frames arrive, /esp32/battery comes from it and the INA219's are ignored.
    "ltc2944.shunt_ohms": 0.005,     # R005 on the module
    "ltc2944.sign": 1.0,             # -1 if charging reads negative as wired
    "ltc2944.prescaler": 256,        # must match the firmware (control register 0xE0)
    # LD2450 radar: where it sits on the robot and which way it faces
    "radar.x_m": 0.10,               # the head's pan axis, ahead of base_link (rear axle)
    "radar.arm_m": 0.0,              # radar ahead of the pan axis, turning with the head
    "radar.yaw_deg": 0.0,            # 0 = facing forward
    "radar.max_m": 6.0,              # targets further away are dropped
    "radar.flip_x": False,           # True if a person on the LEFT reads as right (sensor x sign)
    "radar.on_head": True,           # mounted on the pan/tilt head, looking where the cameras look
    "radar.pan_offset_deg": 0.0,     # head pan reading when the head looks straight ahead
    "radar.head_moving_dps": 25.0,   # head turning faster than this: radar speeds unreliable
    "husky_off_when_asleep": True,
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
        self.raw = None              # last (mm, range status) as sent, for diagnosis

    def reading(self, mm: int, status: int) -> float:
        self.updated_at = time.monotonic()
        self.readings += 1
        self.raw = (mm, status)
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
            self.fault = ("read timeout" if status == TOF_TIMEOUT else
                          f"target too close or window blocked (status 13, {mm} mm)" if status == 13
                          else f"sensor fault (status {status})")
        return self.value

    def stale(self, limit: float) -> bool:
        return time.monotonic() - self.updated_at > limit

    def status(self) -> dict:
        healthy = not self.fault and math.isfinite(self.value)
        distance = self.value * 100.0 if math.isfinite(self.value) else None
        return {"healthy": healthy, "fault": self.fault, "distance": distance,
                "raw_mm": self.raw[0] if self.raw else None,
                "raw_status": self.raw[1] if self.raw else None,
                "age": round(time.monotonic() - self.updated_at, 2) if self.updated_at else None}


class HuskySettings:
    """The HuskyLens mode and the names given to learned IDs, per mode (each
    mode learns its own IDs). ~/.walle/huskylens.json -- not calibration.json."""

    def __init__(self) -> None:
        self.path = config_dir() / "huskylens.json"
        self.mode = "face"
        self.names: dict[str, dict[str, str]] = {}
        try:
            data = json.loads(self.path.read_text())
            if data.get("mode") in HUSKY_MODES:
                self.mode = data["mode"]
            self.names = {m: {str(k): str(v) for k, v in n.items()}
                          for m, n in (data.get("names") or {}).items() if m in HUSKY_MODES}
        except (OSError, ValueError, AttributeError):
            pass

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        tmp = self.path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"mode": self.mode, "names": self.names}, indent=2))
        tmp.replace(self.path)

    def current_names(self) -> dict[str, str]:
        return self.names.setdefault(self.mode, {})


def clean_name(text: str) -> str:
    """What the HuskyLens screen and the frame format can carry."""
    return "".join(c for c in text if c.isascii() and c.isprintable() and c not in ",*$").strip()[:20]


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
        self.charger_pub = self.create_publisher(Float32MultiArray, "/esp32/charger", 10)
        self.charger = None
        self.battery_pub = self.create_publisher(Float32MultiArray, "/esp32/battery", 10)
        self.battery = None
        self._gauge_at = 0.0             # LTC2944 (fw 11): last frame, charge register, Ah counted
        self._gauge_charge = None
        self._gauge_ah = 0.0
        self.cliff_rear_pub = self.create_publisher(Float32, "/esp32/cliff_rear_v", 50)
        self.radar_pub = self.create_publisher(String, "/radar/targets", 10)
        self.radar = []
        self.radar_at = 0.0
        self.head = (0.0, 0.0, 0.0)  # pan deg (+ left), tilt deg (+ down), when
        self.head_rate = 0.0         # pan speed, deg/s
        self.husky_power = True
        self.raw = {}               # last raw values of every frame, for the device check
        self.sonar_status_pub = self.create_publisher(String, "/sonar/status", LATCHED)
        self.husky_pub = self.create_publisher(String, "/huskylens/results", 10)
        self.husky_settings = HuskySettings()
        self.husky = None
        self.husky_at = 0.0
        self._husky_sent_mode = 0.0
        self._husky_last_pub = 0.0
        self.status = StatusPublisher(self, f"ESP32 sensor board on {self.p.port}")

        self.info = None
        self.bad = (0, 0)
        self.sample = None
        self.analog = {}
        self.sleeping = False
        self._last_fast = 0.0
        self._quiet_sent = 0.0
        self._sonar_sent = 0.0
        self._oled_last: bytes | None = None
        self._oled_refresh = 0.0
        self._rates = {"S": 0, "T": 0}
        self._rate_mark = (time.monotonic(), dict(self._rates))
        self.rates = {"S": 0.0, "T": 0.0}

        self.create_subscription(UInt8MultiArray, "/esp32/oled", self._on_oled, 2)
        self.create_subscription(Bool, "/esp32/oled_power", self._on_oled_power, 2)
        self.create_subscription(String, "/huskylens/command", self._on_husky_command, 10)
        self.create_subscription(Bool, "/huskylens/power", self._on_husky_power, 2)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        watch_power_mode(self, self._on_power)
        self.link = Link(self.p.port, self.p.baud, self._on_event)
        slow_when_asleep(self, self.create_timer(0.1, self._watch), 0.5)
        slow_when_asleep(self, self.create_timer(1.0 / self.p.status_hz, self._publish_status), 2.0)

    def _on_power(self, sleeping: bool) -> None:
        self.sleeping = sleeping
        self._send_quiet()
        if self.p.husky_off_when_asleep:
            self._set_husky_power(not sleeping)

    def _set_husky_power(self, on: bool) -> None:
        self.husky_power = on
        self.link.write(encode(f"U,{1 if on else 0}"))

    def _on_husky_power(self, msg: Bool) -> None:
        self._set_husky_power(bool(msg.data))

    def _send_quiet(self) -> None:
        """Quiet while asleep, full rate awake. Re-sent every few seconds while
        asleep: the board lapses back to full rate 15 s after the last one."""
        quiet = self.sleeping and self.p.quiet_when_asleep
        self.link.write(encode(f"Z,{1 if quiet else 0}"))
        self._quiet_sent = time.monotonic()

    def _link_stale(self) -> float:
        return self.p.sleep_link_stale_s if self.sleeping else self.p.link_stale_s

    def _tof_stale(self) -> float:
        return self.p.sleep_tof_stale_s if self.sleeping else self.p.tof_stale_s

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
            if value.cliff_rear_v is not None:
                self.cliff_rear_pub.publish(Float32(data=float(value.cliff_rear_v)))
        elif kind == "tof":
            self._rates["T"] += 1
            name, mm, status = value
            self.raw[f"tof_{name}"] = {"mm": mm, "status": status}
            tof = self.tofs[name]
            self._publish_range(name, tof.reading(mm, status))
        elif kind == "analog":
            self.analog = value
            self.raw["ads1115_mV"] = {f"A{ch}": None if v is None else round(v * 1000) for ch, v in value.items()}
            data = [value.get(ch) for ch in range(4)]
            self.analog_pub.publish(Float32MultiArray(
                data=[math.nan if v is None else float(v) for v in data]))
        elif kind == "charger":
            shunt_v, bus_v = value
            self.raw["charger_ina219"] = {"shunt_uV": round(shunt_v * 1e6), "bus_mV": round(bus_v * 1000)}
            amps = float(self.p.ina219_sign) * shunt_v / self.p.ina219_shunt_ohms - self.p.ina219_offset_a
            self.charger = (amps, bus_v)
            self.charger_pub.publish(Float32MultiArray(data=[float(amps), float(bus_v)]))
        elif kind == "gauge":
            self._on_gauge(value)
        elif kind == "battery":
            if time.monotonic() - self._gauge_at < 2.0:
                return                   # the LTC2944 is the battery source while it reports
            shunt_v, bus_v, int_vs = value
            self.raw["battery_ina219"] = {"shunt_uV": round(shunt_v * 1e6), "bus_mV": round(bus_v * 1000),
                                          "sum_uVs": round(int_vs * 1e6)}
            sign, ohms = float(self.p.battery_sign), float(self.p.battery_shunt_ohms)
            amps = sign * shunt_v / ohms - self.p.battery_offset_a
            ah = sign * int_vs / ohms / 3600.0
            self.battery = (amps, bus_v, ah)
            self.battery_pub.publish(Float32MultiArray(data=[float(amps), float(bus_v), float(ah)]))
        elif kind == "radar":
            self.raw["radar"] = [list(t) for t in value]
            self._on_radar(value)
        elif kind == "husky":
            self._on_husky(value)
        elif kind == "info":
            self.info = value
            self.bad = (value.bad_left, value.bad_right)
            for name in self.tofs:
                self.tofs[name].present = value.devices.get(f"tof_{name}")

    def _on_joints(self, msg: JointState) -> None:
        """Head angles from the gimbal (pan + left, tilt + down, as the URDF has them)."""
        try:
            pan = math.degrees(msg.position[msg.name.index("pan_joint")])
            tilt = math.degrees(msg.position[msg.name.index("tilt_joint")])
        except (ValueError, IndexError):
            return
        now = time.monotonic()
        old_pan, _, at = self.head
        if at and now > at:
            self.head_rate = abs(pan - old_pan) / (now - at)
        self.head = (pan, tilt, now)

    def head_moving(self) -> bool:
        # /joint_states is only sent while the head moves (plus 1 Hz): a stale rate is "still"
        return time.monotonic() - self.head[2] < 0.3 and self.head_rate > self.p.radar_head_moving_dps

    def _on_radar(self, targets) -> None:
        """LD2450 targets (x mm, + = right of the sensor; y mm, ahead; speed cm/s) ->
        robot frame (x ahead, y left), metres. Asleep: once a second."""
        now = time.monotonic()
        self.radar_at = now
        yaw_deg, tilt = self.p.radar_yaw_deg, 0.0
        if self.p.radar_on_head:
            yaw_deg += self.head[0] - self.p.radar_pan_offset_deg
            tilt = math.radians(self.head[1])
        yaw = math.radians(yaw_deg)
        moving = self.p.radar_on_head and self.head_moving()
        people = []
        for x_mm, y_mm, v_cms in targets:
            fwd, left = y_mm / 1000.0, -x_mm / 1000.0          # sensor frame -> x ahead, y left
            if self.p.radar_flip_x:
                left = -left
            dist = math.hypot(fwd, left)
            if dist > self.p.radar_max_m:
                continue
            fwd *= math.cos(tilt)                               # head tilted: horizontal part
            # the radar swings on an arm of radar.arm_m around the pan axis
            arm = self.p.radar_arm_m
            rx = self.p.radar_x_m + arm * math.cos(yaw) + fwd * math.cos(yaw) - left * math.sin(yaw)
            ry = arm * math.sin(yaw) + fwd * math.sin(yaw) + left * math.cos(yaw)
            people.append({"x_m": round(rx, 2), "y_m": round(ry, 2),
                           "distance_m": round(math.hypot(rx, ry), 2),
                           "bearing_deg": round(math.degrees(math.atan2(ry, rx)), 1),
                           "speed_mps": None if moving else round(v_cms / 100.0, 2)})
        self.radar = people
        if self.sleeping and now - getattr(self, "_radar_pub_at", 0.0) < 1.0:
            return
        self._radar_pub_at = now
        self.radar_pub.publish(String(data=json.dumps({"targets": people, "count": len(people),
                                                       "head_moving": moving,
                                                       "head_pan_deg": round(self.head[0], 1)})))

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
        now = time.monotonic()
        if self.sleeping and now - self._quiet_sent > 5.0:
            self._send_quiet()
        link_up = now - self.link.last_frame < self._link_stale()
        for name, tof in self.tofs.items():
            if tof.updated_at and not tof.stale(self._tof_stale()):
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

    # -- HuskyLens ----------------------------------------------------------------
    def _on_husky(self, value) -> None:
        now = time.monotonic()
        self.husky, self.husky_at = value, now
        wanted = HUSKY_MODES.index(self.husky_settings.mode)
        if value.algo != wanted and now - self._husky_sent_mode > 2.0:
            # Board restarted (-1) or the mode was changed: (re)apply it.
            self._husky_sent_mode = now
            self._apply_husky_mode()
        if self.sleeping and now - self._husky_last_pub < 1.0:
            return
        self._husky_last_pub = now
        self.husky_pub.publish(String(data=dumps(self._husky_view())))

    def _husky_view(self) -> dict:
        h = self.husky
        names = self.husky_settings.current_names()
        objects = [] if h is None else [
            {"kind": o.kind, "id": o.id, "name": names.get(str(o.id), "") if o.id else "",
             "x": o.x, "y": o.y, "w": o.w, "h": o.h} for o in h.objects]
        return {"mode": self.husky_settings.mode, "applied": h is not None and
                h.algo == HUSKY_MODES.index(self.husky_settings.mode),
                "learned": h.learned if h else 0, "frame": h.frame if h else None,
                "width": 320, "height": 240, "objects": objects, "names": names,
                # The head ToF sits just under the HuskyLens's lens, looking the same way:
                # its distance belongs to whatever is in the middle of the picture.
                "head_cm": self._head_cm(),
                "age": round(time.monotonic() - self.husky_at, 2) if self.husky_at else None}

    def _head_cm(self) -> float | None:
        head = self.tofs["head"]
        if head.stale(self._tof_stale()) or not math.isfinite(head.value):
            return None
        return round(head.value * 100.0, 1)

    def _apply_husky_mode(self) -> None:
        self.link.write(encode(f"K,{HUSKY_MODES.index(self.husky_settings.mode)}"))
        for ident, name in self.husky_settings.current_names().items():
            self.link.write(encode(f"N,{ident},{name}"))

    def _on_husky_command(self, msg: String) -> None:
        words = msg.data.split()
        if not words:
            return
        cmd, args = words[0].lower(), words[1:]
        settings = self.husky_settings
        try:
            if cmd == "mode" and args and args[0].lower() in HUSKY_MODES:
                settings.mode = args[0].lower()
                self._husky_sent_mode = time.monotonic()
                self._apply_husky_mode()
            elif cmd == "learn" and args:
                ident = int(args[0])
                if not 1 <= ident <= 255:
                    raise ValueError(ident)
                self.link.write(encode(f"L,{ident}"))
                name = clean_name(" ".join(args[1:]))
                if name:
                    settings.current_names()[str(ident)] = name
                    self.link.write(encode(f"N,{ident},{name}"))
            elif cmd == "name" and args:
                ident = int(args[0])
                name = clean_name(" ".join(args[1:]))
                if name:
                    settings.current_names()[str(ident)] = name
                    self.link.write(encode(f"N,{ident},{name}"))
                else:
                    settings.current_names().pop(str(ident), None)
            elif cmd == "forget":
                self.link.write(encode("F"))
                settings.names[settings.mode] = {}
            else:
                self.get_logger().warning(f"huskylens: unknown command {msg.data!r}")
                return
            settings.save()
        except (ValueError, OSError) as exc:
            self.get_logger().warning(f"huskylens: {msg.data!r} failed: {exc}")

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
    def _on_gauge(self, value) -> None:
        """LTC2944 raw registers -> /esp32/battery [amps, volts, Ah since this node started,
        the chip's own register in Ah (wraps), the register's full span in Ah]. The chip
        keeps counting while the Pi is off, so the power node compares its register
        across restarts."""
        charge, volt, curr, temp, status = value
        ohms, sign = float(self.p.ltc2944_shunt_ohms), float(self.p.ltc2944_sign)
        q_ah = 0.340e-3 * (0.05 / ohms) * (int(self.p.ltc2944_prescaler) / 4096.0)
        if self._gauge_charge is not None:
            step = (charge - self._gauge_charge + 32768) % 65536 - 32768     # the register wraps
            self._gauge_ah += sign * step * q_ah
        self._gauge_charge = charge
        volts = 70.8 * volt / 65535.0
        amps = sign * (0.064 / ohms) * (curr - 32767) / 32767.0
        temp_c = 510.0 * temp / 65535.0 - 273.15
        self._gauge_at = time.monotonic()
        self.raw["ltc2944"] = {"charge": charge, "volt": volt, "curr": curr, "temp": temp,
                               "status": status, "temp_c": round(temp_c, 1)}
        self.battery = (amps, volts, self._gauge_ah)
        chip_ah = sign * (charge - 32767) * q_ah
        self.battery_pub.publish(Float32MultiArray(data=[float(amps), float(volts), float(self._gauge_ah),
                                                         float(chip_ah), float(65536 * q_ah)]))

    def _publish_status(self) -> None:
        now = time.monotonic()
        mark, counts = self._rate_mark
        if now - mark >= 2.0:
            self.rates = {k: round((self._rates[k] - counts[k]) / (now - mark), 1) for k in self._rates}
            self._rate_mark = (now, dict(self._rates))
        age = now - self.link.last_frame if self.link.last_frame else None
        link_up = age is not None and age < self._link_stale()
        sides = {name: tof.status() for name, tof in self.tofs.items()}
        sonar = dict(sides["front"])                 # flat keys, as the old UI reads
        sonar.update({"front": sides["front"], "rear": sides["rear"], "head": sides["head"],
                      "source": "esp32 VL53L1X"})
        if not self.sleeping or now - self._sonar_sent >= 2.0:     # asleep: every 2 s
            self._sonar_sent = now
            self.sonar_status_pub.publish(String(data=dumps(sonar)))

        info = self.info
        parser = self.link.parser
        # A command can be lost (e.g. sent while the port was still opening): if the board
        # says the HuskyLens power differs from what we want, send it again (every 2 s).
        if (info and "husky_power" in info.devices and info.devices["husky_power"] != self.husky_power
                and info.firmware >= 8 and now - getattr(self, "_husky_power_sent", 0.0) > 2.0):
            self._husky_power_sent = now
            self.link.write(encode(f"U,{1 if self.husky_power else 0}"))
        status = {
            "port": self.p.port, "connected": self.link.connected, "link_up": link_up,
            "error": self.link.error, "last_frame_age": None if age is None else round(age, 2),
            "firmware": info.firmware if info else None,
            "uptime_s": info.uptime_s if info else None,
            "devices": info.devices if info else {},
            "rates_hz": self.rates, "restarts": parser.restarts,
            "bad_frames": parser.bad_frames, "board_rx_bad": info.rx_bad if info else None,
            "tof_restarts": info.tof_restarts if info else None,
            "bus2_recoveries": info.bus2_recoveries if info else None,
            "port_reopens": self.link.reopens,
            "quiet": info.quiet if info else None,
            "encoders": {"left": self.sample.left if self.sample else None,
                         "right": self.sample.right if self.sample else None,
                         "bad": {"left": self.bad[0], "right": self.bad[1]}},
            "cliff_v": self.sample.cliff_v if self.sample else None,
            "cliff_rear_v": self.sample.cliff_rear_v if self.sample else None,
            "battery": None if self.battery is None else
            {"current_a": round(self.battery[0], 3), "voltage": round(self.battery[1], 2),
             "ah_since_boot": round(self.battery[2], 4)},
            "radar": {"targets": self.radar, "age_s": round(now - self.radar_at, 1) if self.radar_at else None,
                      "frames": info.radar_frames if info else None},
            "husky_power": self.husky_power,
            # every sensor's last raw value, as the board sent it (device check)
            "raw": dict(self.raw, encoders_counts={"left": self.sample.left if self.sample else None,
                                                   "right": self.sample.right if self.sample else None,
                                                   "glitches": list(self.bad)},
                        cliffs_mV={"front": None if not self.sample or self.sample.cliff_v is None
                                   else round(self.sample.cliff_v * 1000),
                                   "rear": None if not self.sample or self.sample.cliff_rear_v is None
                                   else round(self.sample.cliff_rear_v * 1000)},
                        flags=info.devices if info else {}),
            "analog_v": {str(k): v for k, v in self.analog.items()},
            "charger": None if self.charger is None else
            {"current_a": round(self.charger[0], 3), "voltage": round(self.charger[1], 2)},
            "tof": sides,
            "huskylens": {k: v for k, v in self._husky_view().items() if k != "objects"}
            | {"seen": len(self.husky.objects) if self.husky else 0},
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
