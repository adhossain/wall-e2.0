"""
ADS1115 at 0x48: battery voltage on A0, the Sharp GP2Y0A21 cliff sensor on
A1. Publishes /battery (sensor_msgs/BatteryState) and /cliff/state
(walle_interfaces/CliffState, once per conversion, ~80 Hz).

Both sensors share one chip, and a conversion is a MUX write, a wait and a
read; interleave two of those and the battery voltage comes back labelled
as a cliff reading, which looks exactly like a drop. So this one node owns
the chip, and one thread does every conversion in turn.

CLIFF SENSOR. Higher voltage means closer: floor reads high, a drop low.
The threshold is only valid for one beam path, and the sensor was moved for
the ROS2 build -- re-measure with walle_tools' cliff_cal and the result
lands in calibration.json. The old mount (~10 cm up, 30-45 deg forward,
beam path ~13 cm) gave floors 1.31-1.38 V, a table edge <= 0.18 V and a
threshold of 0.86 V; that is kept only as a provisional default.

    beam lands ahead of the bumper            spare budget
    brake slide from full speed      -9 cm
    travel while confirming 4 samples         ~49 ms

FLAT BATTERY (cliff.low_battery_bypass, OFF on this robot). When the Sharp
ran off the HAT's 5 V rail, a sagging 2S pack drooped the rail and the reading
collapsed toward the threshold, producing false cliffs; so below
cliff_min_battery_v the guard switched OFF (bypassed=True) rather than
believe bad data. The sensor now has its own buck converter -- a steady 5 V
whatever the pack does -- so the guard stays on at any voltage and there is
no low-battery cliff warning. Set the parameter true only if the sensor goes
back on a rail that sags with the battery.

BATTERY. The percentage comes from battery_gauge: the measured voltage
corrected for the current (sag under load, lift on the charger) and a Li-ion
curve, so it is neither fooled by the charger nor by a motor start. 100 %
only once the charger has finished.

BATTERY INA219 (fw 8). With battery.source "ina219_battery" the pack voltage
and the NET battery current (charge in minus the robot's draw) come from the
INA219 in the main battery wire (/esp32/battery), standing in for the
LTC2944. It only measures: nothing counts while the robot is off, so after a
start the gauge re-anchors from the rest voltage (battery_gauge). Which
charger is plugged in comes from the two dividers on the ESP32's ADS1115:
A0 = DC jack (green BMS C+), A3 = USB-C input.

REAR CLIFF (fw 8). A second analog IR sensor behind the rear wheels, ADS A1,
arrives on /esp32/cliff_rear_v. RearCliff judges it with its own threshold
from calibration.json -> cliff_rear (walle_tools cliff_cal --rear) and
publishes /cliff/rear/state; the base node refuses REVERSING on a confirmed
drop. Uncalibrated it reports "not calibrated" and blocks nothing: reversing
is the car's way away from a front edge, so it must not be stopped by a
sensor nobody has measured yet.

BATTERY LOG. Once a minute, asleep or awake, a line goes to
~/.walle/battery/YYYY-MM.csv: volts, rest volts, percent, the robot's draw,
the charger current, amp-hours since the last full charge, awake/asleep and
events (charger on/off, full). It answers "is it draining faster?" with
numbers, and full-to-empty amp-hours measure the pack's real capacity.
"""

from __future__ import annotations

import csv
import json
import math
import os
import queue
import statistics
import threading
import time
from collections import deque

from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32, Float32MultiArray
from rclpy.node import Node

from walle_interfaces.msg import CliffState

from . import calibration
from .battery_gauge import Gauge, time_estimates
from .drivers import i2c
from .drivers.adc import make_adc
from .node_util import (ERROR, OK, SENSOR, WARN, StatusPublisher, declare, run, slow_when_asleep,
                        watch_power_mode)

DEFAULTS = {
    "i2c_bus": 1,
    "adc_type": "ads1115",
    "address": 0x48,
    "adc_vref": 5.05,                    # ADS7830 only
    # -- battery
    "battery.channel": 0,
    "battery.divider_top": 4000.0,
    "battery.divider_bottom": 1000.0,
    "battery.calibration": 7.70 / 7.50,
    "battery.cells": 2,                  # in series (2S3P = 2)
    "battery.capacity_ah": 5.0,          # usable pack capacity, for the time-to-full / time-left estimates
    "battery.reserve_pct": 10.0,         # "time left" counts down to this, not to 0 %
    "battery.estimate_smooth_s": 60.0,   # current averaged over about this long for the estimates
    "battery.internal_ohm": 0.15,        # pack + BMS + wiring; sag per amp. Measured from the log
    "battery.warn_v": 6.4,               # LOADED volts: the low-battery alarm
    "battery.log_s": 60.0,               # battery log interval; 0 = no log
    "battery.log_dir": "",               # default ~/.walle/battery
    "battery.poll_s": 2.0,
    # Where the pack voltage comes from: "ina219" = the INA219's bus voltage
    # (VIN- sits on BMS P+; falls back to the divider if it goes quiet), or
    # "adc" = the divider on battery.channel.
    "battery.source": "ina219",          # or "ina219_battery" (fw 8) / "ltc2944" (fw 11): /esp32/battery
    # -- chargers: divider ratios on the ESP32's ADS1115 (pin volts x ratio = input volts)
    "charger.jack_channel": 0,
    "charger.jack_ratio": 30.6,          # 578k / 19.5k as built
    "charger.usbc_channel": 3,
    "charger.usbc_ratio": 7.8,           # 102k / 15k as built
    "charger.plugged_v": 4.5,            # above this a charger counts as plugged in (USB-C PD: 5-20 V)
    # -- cliff
    "cliff.enabled": True,
    "cliff.channel": 1,
    "cliff.threshold_v": 0.86,           # PROVISIONAL: overridden by calibration.json
    "cliff.confirm_samples": 4,
    "cliff.max_plausible_v": 1.70,
    "cliff.noise_limit_fraction": 0.10,
    "cliff.low_battery_bypass": False,     # see FLAT BATTERY above
    "cliff.min_battery_v": 7.00,
    "cliff.restore_battery_v": 7.20,
    # -- pack current (ACS712 in the BMS P+ lead, through a divider, on A3)
    # zero_v, volts_per_amp and charge_sign come from calibration.json ->
    # current, measured with walle_tools current_cal. Until then the raw
    # voltage is reported and charging is "unknown".
    "current.enabled": True,
    "current.channel": 3,
    "current.poll_s": 0.25,
    "current.charge_threshold_a": 0.15,
    # Used until current_cal writes a measured calibration. ACS712ELC-30A at
    # 5 V: zero at 2.5 V, 66 mV/A, seen through a 10k/10k divider -> half that
    # at the ADS pin. Charging pulls the output below zero, hence sign -1.
    "current.zero_v": 1.25,
    "current.volts_per_amp": 0.033,
    "current.charge_sign": -1.0,
    # What the ACS712 is in: "load" = between the battery and the robot (it reads
    # the robot's draw; charging comes from the INA219 in the charger line), or
    # "battery" = the pack lead (charger and load mixed: the old single-sensor setup).
    "current.line": "load",
    "status_hz": 2.0,
}

BATTERY_ABSENT_V = 1.0


PAUSED = "paused while asleep"
OFF_SCALE = "reading off the scale -- something right under the cliff sensor"


class RearCliff:
    """The rear cliff sensor: threshold + confirm count + spike ceiling, like the
    front one but without the noise judge (it only ever blocks reversing)."""

    def __init__(self, node: Node, confirm: int) -> None:
        saved = calibration.read().get("cliff_rear", {})
        self.threshold = saved.get("threshold_v")
        self.max_plausible = float(saved.get("max_plausible_v", 3.2))
        self.confirm = confirm
        self.below_count = 0
        self.voltage = math.nan
        self.at = 0.0
        self.detected = False
        self.spikes = 0
        self.pub = node.create_publisher(CliffState, "/cliff/rear/state", SENSOR)
        self.raw_pub = node.create_publisher(Float32, "/cliff/rear/raw", SENSOR)
        self.node = node
        node.create_subscription(Float32, "/esp32/cliff_rear_v", self._on_sample, 50)

    @property
    def calibrated(self) -> bool:
        return self.threshold is not None

    def _on_sample(self, msg: Float32) -> None:
        v = float(msg.data)
        if self.raw_pub.get_subscription_count():
            self.raw_pub.publish(Float32(data=v))
        out = CliffState()
        out.header.stamp = self.node.get_clock().now().to_msg()
        out.threshold = float(self.threshold) if self.calibrated else math.nan
        out.battery_voltage = math.nan
        if v > self.max_plausible:
            self.spikes += 1
            out.voltage, out.fault = float(self.voltage), OFF_SCALE
        elif not self.calibrated:
            self.voltage, self.at = v, time.monotonic()
            out.voltage, out.fault = v, "not calibrated -- run cliff_cal --rear"
        else:
            self.voltage, self.at = v, time.monotonic()
            below = v < float(self.threshold)
            self.below_count = self.below_count + 1 if below else 0
            self.detected = self.below_count >= self.confirm
            out.voltage, out.below, out.detected, out.healthy = v, below, self.detected, True
        out.spikes = self.spikes
        self.pub.publish(out)

    def status(self) -> dict:
        fresh = time.monotonic() - self.at < 1.0
        return {"calibrated": self.calibrated, "threshold": self.threshold,
                "voltage": round(self.voltage, 3) if fresh else None,
                "detected": self.detected and fresh, "spikes": self.spikes,
                "fault": "" if self.calibrated and fresh else
                "not calibrated -- run cliff_cal --rear" if not self.calibrated else "no reading"}


class EspAdc:
    """The ADS1115 on the ESP32 sensor board, read through the esp32 node.

    Same read_voltage(channel) as the local chips. The cliff channel hands
    out each new sample once (the board samples it at 100 Hz), so the cliff
    loop runs at the sensor's pace; the others return the latest value, or
    None once it is more than two seconds old."""

    available = True
    STALE_S = 2.0

    def __init__(self, node: Node, cliff_channel: int) -> None:
        self.cliff_channel = cliff_channel
        self.latest: dict[int, tuple[float, float]] = {}
        # Short on purpose: after a pause (asleep) only fresh samples count.
        self.cliff = queue.Queue(maxsize=20)
        node.create_subscription(Float32, "/esp32/cliff_v", self._on_cliff, 50)
        node.create_subscription(Float32MultiArray, "/esp32/analog", self._on_analog, 10)

    def _on_cliff(self, msg: Float32) -> None:
        while True:
            try:
                self.cliff.put_nowait(float(msg.data))
                return
            except queue.Full:
                try:
                    self.cliff.get_nowait()
                except queue.Empty:
                    pass

    def _on_analog(self, msg: Float32MultiArray) -> None:
        now = time.monotonic()
        for channel, value in enumerate(msg.data):
            if math.isfinite(value):
                self.latest[channel] = (float(value), now)

    def read_voltage(self, channel: int) -> float | None:
        if channel == self.cliff_channel:
            try:
                return self.cliff.get(timeout=0.1)
            except queue.Empty:
                return None
        value = self.latest.get(channel)
        if value is None or time.monotonic() - value[1] > self.STALE_S:
            return None
        return value[0]

class PowerNode(Node):
    def __init__(self) -> None:
        super().__init__("power")
        self.p = declare(self, DEFAULTS)
        saved = calibration.read().get("cliff", {})
        self.threshold = float(saved.get("threshold_v", self.p.cliff_threshold_v))
        self.max_plausible = float(saved.get("max_plausible_v", self.p.cliff_max_plausible_v))
        if saved:
            self.get_logger().info(f"cliff threshold {self.threshold:.3f} V, spike ceiling "
                                   f"{self.max_plausible:.2f} V from calibration.json")

        self.on_esp32 = str(self.p.adc_type).lower() == "esp32"
        if self.on_esp32:
            self.adc = EspAdc(self, self.p.cliff_channel)
            self.adc_name = "ADS1115 on the ESP32 sensor board"
        else:
            i2c.configure(self.p.i2c_bus)
            self.adc = make_adc(self.p.adc_type, self.p.address, self.p.adc_vref)
            self.adc_name = f"ADC at 0x{self.p.address:02X}"
        divider = self.p.battery_divider_bottom / (self.p.battery_divider_top
                                                   + self.p.battery_divider_bottom)
        self.ratio = self.p.battery_calibration / divider

        # battery
        self.samples: deque[float] = deque(maxlen=9)
        self.voltage = 0.0
        self.percent = 0
        self.gauge = Gauge(self.p.battery_cells, self.p.battery_internal_ohm,
                           capacity_ah=float(self.p.battery_capacity_ah))
        self.log_dir = os.path.expanduser(self.p.battery_log_dir
                                          or str(calibration.config_dir() / "battery"))
        self._restored = False
        self.present = False
        self.low = False
        # cliff
        self.cliff_voltage = math.nan
        self.detected = False
        self.healthy = False
        self.bypassed = False
        self.fault = "no reading yet" if self.p.cliff_enabled else "disabled in config"
        self.spikes = 0
        self._last_valid = time.monotonic()
        self._below = 0
        self._above = 0
        self._window: deque[float] = deque(maxlen=20)
        # pack current
        cal = calibration.read().get("current", {})
        self.current_zero_v = cal.get("zero_v", self.p.current_zero_v)
        self.current_volts_per_amp = cal.get("volts_per_amp", self.p.current_volts_per_amp)
        self.current_sign = float(cal.get("charge_sign", self.p.current_charge_sign))
        self.current_samples: deque[float] = deque(maxlen=8)
        self.current_pin_v = math.nan
        self.current_a = math.nan          # positive = into the pack (charging)
        self.charging: bool | None = None  # None until calibrated
        # INA219 in the charger line (ESP32 board): amps into the battery, its voltage
        self.charger_a = math.nan
        self.charger_v = math.nan
        self.charger_at = 0.0
        self.load_a = math.nan             # what the robot draws (ACS712 on the load line)
        self.voltage_source = ""
        # battery INA219 (fw 8): net amps into the battery, pack volts
        self.bat_a = math.nan
        self.bat_v = math.nan
        self.bat_ah = math.nan
        self._usb_above_since = None     # USB-C input clearly above the battery since
        self.chip_ah = math.nan          # LTC2944 register (Ah), compared across restarts
        self.chip_span_ah = math.nan
        self.bat_at = 0.0
        self.analog = [math.nan] * 4
        self.net_smooth = math.nan         # net battery current, averaged, for the time estimates
        self.net_smooth_at = 0.0

        if self.on_esp32:
            self.create_subscription(Float32MultiArray, "/esp32/charger", self._on_charger, 10)
            self.create_subscription(Float32MultiArray, "/esp32/battery", self._on_battery_ina, 10)
            self.create_subscription(Float32MultiArray, "/esp32/analog", self._on_analog_pins, 10)
            self.rear_cliff = RearCliff(self, int(self.p.cliff_confirm_samples))
        else:
            self.rear_cliff = None
        self.battery_pub = self.create_publisher(BatteryState, "/battery", 10)
        self.cliff_pub = self.create_publisher(CliffState, "/cliff/state", SENSOR)
        # Every conversion, spikes included -- for calibration tools only.
        # The guard uses /cliff/state, which never carries a discarded spike.
        self.cliff_raw_pub = self.create_publisher(Float32, "/cliff/raw", SENSOR)
        self.status = StatusPublisher(self, self.adc_name)
        self.sleeping = False
        watch_power_mode(self, self._on_power)
        slow_when_asleep(self, self.create_timer(1.0 / self.p.status_hz, self._publish_status), 2.0)
        if self.p.battery_log_s > 0:
            self.create_timer(float(self.p.battery_log_s), self._log_battery)

        if not self.adc.available:
            self.fault = i2c.IMPORT_ERROR or f"ADC not available at 0x{self.p.address:02X}"
            self.get_logger().error(f"{self.fault} -- no battery reading, and the cliff "
                                    "guard will refuse forward driving")
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="adc", daemon=True)
        self._thread.start()

    def _on_power(self, sleeping: bool) -> None:
        """Asleep: no cliff sampling (the car is not moving), battery and
        current only now and then. Awake: the cliff sensor must re-prove a
        full steady window before the guard trusts it again."""
        if not sleeping:
            self._window.clear()
            self._below = self._above = 0
            self.healthy = False
            self.fault = "waking up"
        elif self.p.cliff_enabled:
            self.healthy = False
            self.fault = PAUSED
        self.sleeping = sleeping

    # -- the one thread that talks to the chip --------------------------------
    def _loop(self) -> None:
        next_battery = 0.0
        next_current = 0.0
        misses = 0
        while self._running:
            now = time.monotonic()
            if now >= next_battery:
                self._read_battery()
                # Fill the filter quickly at start-up so the UI has a reading
                # within a second rather than ten.
                filling = len(self.samples) < self.samples.maxlen
                idle_poll = 10.0 if self.sleeping else self.p.battery_poll_s
                next_battery = now + (0.3 if filling else idle_poll)
            if self.p.current_enabled and now >= next_current:
                self._read_current()
                next_current = now + (2.0 if self.sleeping else self.p.current_poll_s)
            if self.sleeping:
                time.sleep(0.2)
                continue
            if not self.p.cliff_enabled:
                time.sleep(0.05)
                continue
            voltage = self.adc.read_voltage(self.p.cliff_channel)
            if voltage is None:
                misses += 1
                if misses > 10:
                    self.healthy = False
                    self.fault = ("no cliff readings from the ESP32" if self.on_esp32
                              else "ADC not responding")
                    self._publish_cliff(False)
                time.sleep(0.02)
                continue
            if misses > 10 and not self.healthy:
                # readings are back: say what the sensor is waiting for now
                self.fault = (f"reads {voltage:.2f} V, below the {self.threshold:.2f} V threshold -- "
                              "re-calibrate with cliff_cal" if voltage < self.threshold
                              else "waiting for a steady floor reading")
            misses = 0
            self._cliff_sample(voltage)

    def _on_charger(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 2:
            return
        self.charger_a, self.charger_v = float(msg.data[0]), float(msg.data[1])
        self.charger_at = time.monotonic()
        self._update_charging()

    def _charger_fresh(self) -> bool:
        return time.monotonic() - self.charger_at < 2.0

    def _on_battery_ina(self, msg: Float32MultiArray) -> None:
        if len(msg.data) < 3:
            return
        self.bat_a, self.bat_v, self.bat_ah = (float(x) for x in msg.data[:3])
        if len(msg.data) >= 5:          # LTC2944 (fw 11): the chip's own register, and its span
            self.chip_ah, self.chip_span_ah = float(msg.data[3]), float(msg.data[4])
        self.bat_at = time.monotonic()
        self._update_charging()

    def _battery_ina_fresh(self) -> bool:
        return (self.p.battery_source in ("ina219_battery", "ltc2944")
                and time.monotonic() - self.bat_at < 2.0)

    def _on_analog_pins(self, msg: Float32MultiArray) -> None:
        self.analog = [float(x) for x in msg.data[:4]] + [math.nan] * (4 - len(msg.data[:4]))

    def chargers(self) -> dict:
        """Input voltages of both chargers from their dividers, and which are plugged in."""
        def volts(channel: int, ratio: float) -> float | None:
            pin = self.analog[channel] if 0 <= channel < len(self.analog) else math.nan
            return None if math.isnan(pin) else round(pin * ratio, 2)
        jack = volts(int(self.p.charger_jack_channel), float(self.p.charger_jack_ratio))
        usbc = volts(int(self.p.charger_usbc_channel), float(self.p.charger_usbc_ratio))
        limit = float(self.p.charger_plugged_v)
        battery_v = self.voltage if self.present else 0.0

        def usb_plugged() -> bool:
            # Without the blocking diode the battery leaks back through the charger
            # board's MOSFET body diodes and charges its input capacitor to about the
            # battery voltage minus 0.4 V, unplugged or not. So USB-C counts as plugged
            # when the charger supplies current, or its input is clearly ABOVE the battery
            # (the leak always sits below it).
            # 2026-12-28: behind the ideal diode the input still floats to ~battery - 0.6 V
            # through leakage, and a motor start sags the battery below it, so "above"
            # needs a clear 1 V margin held for 3 s; current flowing counts at once.
            supplying = self._charger_fresh() and self.charger_a > 0.05
            now = time.monotonic()
            if usbc is not None and usbc > limit and usbc > battery_v + 1.0:
                if self._usb_above_since is None:
                    self._usb_above_since = now
            else:
                self._usb_above_since = None
            above = self._usb_above_since is not None and now - self._usb_above_since >= 3.0
            return supplying or above
        plugged = []
        if jack is not None and jack > limit:
            plugged.append("DC jack")
        if usb_plugged():
            plugged.append("USB-C")
        return {"dc_jack_v": jack, "usb_c_v": usbc, "plugged": plugged}

    def _update_charging(self) -> None:
        """Charging = current flowing in from the charger. With the INA219 in
        the charger line that is measured directly, so the robot's own draw
        cannot flip it. Without it (or with the ACS712 in the pack lead), the
        net pack current decides, as before. Hysteresis: on above the
        threshold, off below half of it."""
        if self._battery_ina_fresh():
            flow = self.bat_a            # net: covers both chargers, minus the robot's draw
        elif self._charger_fresh():
            flow = self.charger_a
        elif self.p.current_line == "battery" and not math.isnan(self.current_a):
            flow = self.current_a
        else:
            self.charging = None
            return
        threshold = self.p.current_charge_threshold_a
        self.charging = flow > (threshold / 2.0 if self.charging else threshold)

    def battery_current(self) -> float:
        """Amps into the battery (+ charging, - discharging), the ROS convention."""
        if self._battery_ina_fresh():
            return self.bat_a
        if self.p.current_line == "battery":
            return self.current_a
        if math.isnan(self.load_a):
            return math.nan
        return (self.charger_a if self._charger_fresh() else 0.0) - self.load_a

    def _read_current(self) -> None:
        """ACS712 output (via its divider), median of the last few samples: motor PWM
        on the shared rail makes single readings jumpy."""
        pin = self.adc.read_voltage(self.p.current_channel)
        if pin is None:
            return
        self.current_samples.append(pin)
        self.current_pin_v = statistics.median(self.current_samples)
        if not self.current_volts_per_amp or self.current_zero_v is None:
            return
        self.current_a = ((self.current_pin_v - float(self.current_zero_v))
                          / float(self.current_volts_per_amp) * self.current_sign)
        if self.p.current_line == "load":
            # Same formula, other meaning: current flowing out of the battery
            # into the robot reads as "discharging", so the draw is its negative.
            self.load_a = -self.current_a
        self._update_charging()

    def _read_battery(self) -> None:
        if self._battery_ina_fresh() and self.bat_v > 0.5:
            self.voltage_source = "LTC2944" if self.p.battery_source == "ltc2944" else "battery INA219"
            self.samples.append(self.bat_v)
        elif self.p.battery_source == "ina219" and self._charger_fresh() and self.charger_v > 0.5:
            self.voltage_source = "INA219"
            self.samples.append(self.charger_v)
        else:
            pin = self.adc.read_voltage(self.p.battery_channel)
            if pin is None:
                return
            self.voltage_source = f"divider on A{self.p.battery_channel}"
            self.samples.append(pin * self.ratio)
        if len(self.samples) < 3:
            return
        # A motor stall injects noise into the 5 V rail; median-filter it so
        # the low-battery alarm does not cry wolf every time the wheels bite.
        median = statistics.median(self.samples)
        kept = [v for v in self.samples if abs(v - median) < 0.8] or [median]
        self.voltage = sum(kept) / len(kept)
        if self.voltage >= BATTERY_ABSENT_V:
            if not self._restored:
                self._restore_gauge()
            counter = (self.bat_ah if self.p.battery_source == "ltc2944" and self._battery_ina_fresh()
                       and not math.isnan(self.bat_ah) else None)
            self.percent = self.gauge.update(self.voltage, self.battery_current(), self.charging,
                                             counter_ah=counter)
            self._smooth_net()
        # Under a volt is not a flat 2S pack, it is no pack: a divider with
        # nothing on it, or a floating input on the bench. Treating it as
        # "low" would sound the alarm every minute and -- worse -- switch the
        # cliff guard OFF as if the battery had sagged.
        self.present = self.voltage >= BATTERY_ABSENT_V
        self.low = self.present and self.voltage < self.p.battery_warn_v
        self._update_bypass()

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = float(self.voltage)
        msg.percentage = self.percent / 100.0
        msg.present = self.present
        msg.power_supply_technology = BatteryState.POWER_SUPPLY_TECHNOLOGY_LION
        msg.power_supply_status = {
            True: BatteryState.POWER_SUPPLY_STATUS_CHARGING,
            False: BatteryState.POWER_SUPPLY_STATUS_DISCHARGING,
            None: BatteryState.POWER_SUPPLY_STATUS_UNKNOWN}[self.charging]
        if not self.present:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_UNKNOWN
        elif self.low:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_DEAD
        else:
            msg.power_supply_health = BatteryState.POWER_SUPPLY_HEALTH_GOOD
        msg.design_capacity = math.nan
        msg.capacity = math.nan
        msg.charge = math.nan
        msg.current = float(self.battery_current())
        msg.temperature = math.nan
        self.battery_pub.publish(msg)

    def _smooth_net(self) -> None:
        """Exponential average of the net current: a motor start must not make
        'time left' jump from 9 h to 40 min."""
        net, now = self.battery_current(), time.monotonic()
        if math.isnan(net):
            return
        if math.isnan(self.net_smooth) or (self.net_smooth > 0) != (net > 0) and abs(net) > 0.2:
            self.net_smooth = net                    # first reading, or the charger came / went
        else:
            alpha = min(1.0, (now - self.net_smooth_at) / max(1.0, float(self.p.battery_estimate_smooth_s)))
            self.net_smooth += alpha * (net - self.net_smooth)
        self.net_smooth_at = now

    def estimates(self) -> dict:
        if not self.present:
            return {"time_to_full_min": None, "time_left_min": None}
        out = time_estimates(self.percent, self.net_smooth, float(self.p.battery_capacity_ah),
                             float(self.p.battery_reserve_pct))
        out["capacity_ah"] = float(self.p.battery_capacity_ah)
        return out

    # -- battery log --------------------------------------------------------------
    def _state_file(self) -> str:
        return os.path.join(self.log_dir, "state.json")

    def _restore_gauge(self) -> None:
        """Amp-hours since full survive a restart. With the LTC2944 the chip counted
        whatever happened while the robot was off. Without it, a pack that RESTS near
        4.1 V/cell (charged with the robot off) starts at 0. Not while a charger is
        pushing current in: that lifts the voltage too (2026-12-27: a restart while
        charging at 20.5 V wrongly read as full)."""
        self._restored = True
        net = self.battery_current()
        counting = self.p.battery_source == "ltc2944" and not math.isnan(self.chip_ah)
        resting = not math.isnan(net) and abs(net) < 0.15
        if not counting and resting and self.voltage / self.gauge.cells >= 4.10:
            self.gauge.events.append("full (charged while off)")
            return
        try:
            with open(self._state_file(), encoding="utf-8") as f:
                state = json.load(f)
            self.gauge.ah_since_full = float(state.get("ah_since_full", 0.0))
            # LTC2944: what the chip counted while the robot was off (charged or drained).
            # The register wraps, so take the shorter way round. A chip that lost power
            # restarts at mid-scale; the gauge's voltage re-sync catches that.
            saved = state.get("chip_ah")
            if saved is not None and not math.isnan(self.chip_ah) and self.chip_span_ah > 0:
                span = self.chip_span_ah
                moved = (self.chip_ah - float(saved) + span / 2) % span - span / 2
                self.gauge.ah_since_full = max(0.0, self.gauge.ah_since_full - moved)
                self.gauge.events.append(f"while off: {moved:+.3f} Ah")
        except (OSError, ValueError, TypeError):
            pass

    def _log_battery(self) -> None:
        if not self.present:
            return
        g = self.gauge
        def num(value, digits):
            return "" if value is None or math.isnan(value) else round(value, digits)
        row = {"time": time.strftime("%Y-%m-%d %H:%M:%S"),
               "state": "asleep" if self.sleeping else "awake",
               "volts": num(self.voltage, 3), "rest_volts": num(g.rest_v, 3),
               "percent": self.percent, "load_a": num(self.load_a, 3),
               "charger_a": num(self.charger_a, 3) if self._charger_fresh() else 0.0,
               "net_a": num(self.battery_current(), 3), "charging": int(bool(self.charging)),
               "ah_since_full": round(g.ah_since_full, 4),
               "event": "; ".join(g.take_events())}
        try:
            os.makedirs(self.log_dir, exist_ok=True)
            path = os.path.join(self.log_dir, time.strftime("%Y-%m") + ".csv")
            new = not os.path.exists(path)
            with open(path, "a", newline="", encoding="utf-8") as f:
                writer = csv.DictWriter(f, fieldnames=list(row))
                if new:
                    writer.writeheader()
                writer.writerow(row)
            with open(self._state_file() + ".tmp", "w", encoding="utf-8") as f:
                json.dump({"ah_since_full": g.ah_since_full, "at": row["time"],
                           "chip_ah": None if math.isnan(self.chip_ah) else round(self.chip_ah, 5)}, f)
            os.replace(self._state_file() + ".tmp", self._state_file())
        except OSError as exc:
            self.get_logger().warning(f"battery log: {exc}", throttle_duration_sec=600.0)

    def _update_bypass(self) -> None:
        if not self.p.cliff_low_battery_bypass:
            if self.bypassed:
                self.bypassed = False
                self.get_logger().info("cliff guard back on: low-battery bypass disabled")
            return
        if not self.present:
            if self.bypassed:
                self.bypassed = False
                self.get_logger().warning("battery reading lost: cliff guard back ON")
            return                      # no battery reading: leave the guard on
        if not self.bypassed and self.voltage < self.p.cliff_min_battery_v:
            self.bypassed = True
            self.get_logger().warning(
                f"CLIFF GUARD OFF: battery {self.voltage:.2f} V is below "
                f"{self.p.cliff_min_battery_v:.2f} V, the Sharp's reading cannot be "
                "trusted. No fall protection.")
        elif self.bypassed and self.voltage >= self.p.cliff_restore_battery_v:
            self.bypassed = False
            self.get_logger().info(f"cliff guard back on: battery {self.voltage:.2f} V")

    def _cliff_sample(self, voltage: float) -> None:
        # The GP2Y0A21 emits spurious high spikes when nothing is in range. A
        # spike decodes as "something very close", i.e. solid floor, so over
        # an edge the sensor would alternate between genuine low readings and
        # false floor. Anything well above the floor reading is discarded.
        if self.cliff_raw_pub.get_subscription_count():      # only for calibration tools
            self.cliff_raw_pub.publish(Float32(data=float(voltage)))
        if voltage > self.max_plausible:
            # Still not counted toward tripping or clearing -- that is what
            # keeps spikes from masking a real edge -- but the state is
            # published, or everyone downstream sees a dead sensor. Nothing
            # but off-scale readings means something is right under the
            # sensor, closer than its range: not a drop, and not trustworthy.
            self.spikes += 1
            if time.monotonic() - self._last_valid > 1.0 and self.p.cliff_enabled:
                if self.healthy or self.fault != OFF_SCALE:
                    self.get_logger().warning(f"cliff sensor off the scale ({voltage:.2f} V): "
                                              "something right under it")
                self.healthy = False
                self.fault = OFF_SCALE
            self._publish_cliff(False)
            return
        self._last_valid = time.monotonic()
        self.cliff_voltage = voltage
        self._window.append(voltage)
        threshold = self.threshold
        confirm = self.p.cliff_confirm_samples
        if (not self.healthy and len(self._window) == self._window.maxlen
                and max(self._window) < threshold and not self.fault.startswith("erratic")):
            # a whole window below the threshold: an edge -- or a threshold that no longer
            # fits the sensor (a new sensor or mount). Say both rather than "no reading".
            self.fault = (f"reads {voltage:.2f} V, below the {threshold:.2f} V threshold: over "
                          "an edge, or re-calibrate with cliff_cal")

        # An erratic reading is a wiring fault. Only judged on a full window
        # that is ALL floor: a window spanning a genuine edge holds both
        # ~1.3 V and ~0.15 V, and used to make the sensor condemn its own
        # wiring every time it found a real cliff. The limit is proportional
        # to the reading, because driving vibration alone is 2-3% of it.
        if len(self._window) == self._window.maxlen and min(self._window) >= threshold:
            mean = statistics.fmean(self._window)
            spread = statistics.pstdev(self._window)
            if spread > mean * self.p.cliff_noise_limit_fraction:
                if self.healthy:
                    self.get_logger().warning(f"cliff sensor is thrashing (sd {spread:.4f} V "
                                              f"on a {mean:.2f} V floor)")
                self.healthy = False
                self.fault = ("erratic reading -- check the cliff sensor's wiring on "
                              f"ADS1115 A{self.p.cliff_channel}")
            else:
                if not self.healthy:
                    self.get_logger().info(f"cliff sensor steady (sd {spread:.4f} V)")
                self.healthy = True
                self.fault = ""

        below = voltage < threshold
        if below:
            self._below += 1
            self._above = 0
            if self._below >= confirm and not self.detected:
                self.detected = True
                self.get_logger().warning(f"cliff detected: {voltage:.3f} V below "
                                          f"{threshold:.2f} V for {self._below} readings")
        else:
            self._above += 1
            self._below = 0
            # Clearing needs the same confirmation as tripping, so one stray
            # reflection cannot make the edge go away.
            if self.detected and self._above >= confirm:
                self.detected = False
                self.get_logger().info(f"cliff sensor sees floor again: {voltage:.3f} V")
        self._publish_cliff(below)

    def _publish_cliff(self, below: bool) -> None:
        msg = CliffState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = float(self.cliff_voltage)
        msg.threshold = float(self.threshold)
        msg.below = below
        msg.detected = self.detected
        msg.healthy = self.healthy
        msg.bypassed = self.bypassed
        msg.fault = "" if self.healthy else self.fault
        msg.spikes = self.spikes
        msg.battery_voltage = float(self.voltage) if self.voltage else math.nan
        msg.min_battery_v = float(self.p.cliff_min_battery_v)
        msg.restore_battery_v = float(self.p.cliff_restore_battery_v)
        self.cliff_pub.publish(msg)

    def _publish_status(self) -> None:
        status = {
            "battery": {"available": self.adc.available, "present": self.present,
                        "voltage": round(self.voltage, 2) if self.present else 0.0,
                        "percent": self.percent if self.present else 0, "low": self.low,
                        "rest_v": round(self.gauge.rest_v, 2) if self.present
                        and not math.isnan(self.gauge.rest_v) else None,
                        "full": self.gauge.full,
                        "ah_since_full": round(self.gauge.ah_since_full, 3),
                        "charging": self.charging,
                        "current_a": None if math.isnan(self.battery_current())
                        else round(self.battery_current(), 2),
                        "load_a": None if math.isnan(self.load_a) else round(self.load_a, 2),
                        "charger_a": round(self.charger_a, 3) if self._charger_fresh() else None,
                        "charger_v": round(self.charger_v, 2) if self._charger_fresh() else None,
                        "current_line": self.p.current_line,
                        "voltage_source": self.voltage_source,
                        "current_pin_v": None if math.isnan(self.current_pin_v)
                        else round(self.current_pin_v, 4),
                        "current_calibrated": self.charging is not None,
                        "battery_ina219": None if not self._battery_ina_fresh() else
                        {"current_a": round(self.bat_a, 3), "voltage": round(self.bat_v, 2),
                         "ah_since_esp32_start": round(self.bat_ah, 4)},
                        "chargers": self.chargers(),
                        **self.estimates()},
            "cliff": {"enabled": self.p.cliff_enabled, "bypassed": self.bypassed,
                      "battery_v": round(self.voltage, 2) if self.voltage else None,
                      "min_battery_v": self.p.cliff_min_battery_v,
                      "restore_battery_v": self.p.cliff_restore_battery_v,
                      "detected": self.detected, "healthy": self.healthy,
                      "fault": "" if self.healthy else self.fault,
                      "voltage": None if math.isnan(self.cliff_voltage)
                      else round(self.cliff_voltage, 3),
                      "threshold": self.threshold, "max_plausible_v": self.max_plausible,
                      "spikes": self.spikes},
            "cliff_rear": self.rear_cliff.status() if self.rear_cliff else None,
        }
        if not self.adc.available:
            level, message = ERROR, self.fault
        elif self.low:
            level, message = WARN, f"battery low: {self.voltage:.2f} V"
        elif self.p.cliff_enabled and not self.healthy:
            level, message = WARN, f"cliff: {self.fault}"
        else:
            level, message = OK, f"{self.voltage:.2f} V"
        self.status.publish(status, level, message)

    def shutdown(self) -> None:
        self._running = False


def main(args=None) -> None:
    run(PowerNode, args)


if __name__ == "__main__":
    main()
