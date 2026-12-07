"""Record charging and battery behaviour to the SD card, for later analysis.

    ros2 run walle_tools charge_log                 (robot stack running)
    ros2 run walle_tools charge_log --name ldnio    file name tag (default: charge)
    ros2 run walle_tools charge_log --allow-sleep   let the robot doze off as usual

Press Enter to start recording, then plug in the charger. While recording,
type a note and press Enter to mark an event in the file (e.g. "plugged",
"unplugged", "robot off"). Ctrl+C stops.

Writes ~/.walle/charge-logs/<name>-YYYYmmdd-HHMMSS.csv at 10 rows/s, flushed
and synced to the card every second, so the data survives a sudden power cut.

Columns: time, t_s, mode, charger_a / charger_v (charger INA219, into the
pack), battery_a / battery_v (battery INA219), usb_c_v / jack_v (charger input
dividers, ADS A3 / A0), *_age_s (seconds since that sensor last reported),
note.

By default the robot is kept awake while recording (steady, fast sensor
frames); the normal 5-minute sleep timer is restored on exit or reboot.
"""

from __future__ import annotations

import json
import math
import os
import ssl
import subprocess
import sys
import threading
import time
import urllib.request
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray

USBC_RATIO, JACK_RATIO = 7.8, 30.6      # walle.yaml charger.usbc_ratio / jack_ratio
USBC_CH, JACK_CH = 3, 0                 # ADS1115 channels
RATE_HZ = 10.0
WEB = "https://localhost:5000"
LOG_DIR = Path.home() / ".walle" / "charge-logs"
IDLE_DEFAULT = 300

COLUMNS = ["time", "t_s", "mode", "charger_a", "charger_v", "battery_a", "battery_v",
           "usb_c_v", "jack_v", "charger_age_s", "battery_age_s", "analog_age_s", "note"]


def web(path: str) -> dict | None:
    ctx = ssl.create_default_context()
    ctx.check_hostname, ctx.verify_mode = False, ssl.CERT_NONE
    try:
        with urllib.request.urlopen(WEB + path, timeout=2, context=ctx) as r:
            return json.loads(r.read() or b"null")
    except Exception:
        return None


def set_idle(seconds: int) -> None:
    subprocess.run(["ros2", "param", "set", "/web", "power.idle_timeout_s", str(seconds)],
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=30)


class Recorder(Node):
    def __init__(self) -> None:
        super().__init__("charge_log")
        self.charger = self.battery = self.analog = None
        self.charger_at = self.battery_at = self.analog_at = 0.0
        self.mode = "?"
        for topic, cb in (("/esp32/charger", self._on_charger), ("/esp32/battery", self._on_battery),
                          ("/esp32/analog", self._on_analog)):
            self.create_subscription(Float32MultiArray, topic, cb, 10)

    def _on_charger(self, m):
        self.charger, self.charger_at = list(m.data), time.monotonic()

    def _on_battery(self, m):
        self.battery, self.battery_at = list(m.data), time.monotonic()

    def _on_analog(self, m):
        self.analog, self.analog_at = list(m.data), time.monotonic()


def fmt(v, nd=3) -> str:
    return "" if v is None or (isinstance(v, float) and math.isnan(v)) else f"{v:.{nd}f}"


def main() -> None:
    args = sys.argv[1:]
    name = args[args.index("--name") + 1] if "--name" in args else "charge"
    keep_awake = "--allow-sleep" not in args

    rclpy.init()
    node = Recorder()
    def spin():
        try:
            rclpy.spin(node)
        except Exception:
            pass                     # shutting down
    threading.Thread(target=spin, daemon=True).start()

    def poll_mode():
        while True:
            t = web("/api/telemetry")
            if t:
                node.mode = (t.get("power") or {}).get("mode", "?")
            time.sleep(2)
    threading.Thread(target=poll_mode, daemon=True).start()

    if keep_awake:
        web("/api/command?c=wake")
        set_idle(0)
        print("Robot kept awake while recording (sleep timer restored on exit).")

    print("Waiting for sensor data...", end="", flush=True)
    t0 = time.monotonic()
    while node.charger is None and time.monotonic() - t0 < 15:
        time.sleep(0.2)
    print(" ok" if node.charger is not None else " none yet (recording anyway)")

    input("\nPress Enter to START recording, then plug in the charger... ")
    LOG_DIR.mkdir(parents=True, exist_ok=True)
    path = LOG_DIR / f"{name}-{datetime.now():%Y%m%d-%H%M%S}.csv"
    fh = open(path, "w", buffering=1)
    fh.write(",".join(COLUMNS) + "\n")
    notes: list[str] = ["start"]
    lock = threading.Lock()

    def read_notes():
        for line in sys.stdin:
            with lock:
                notes.append(line.strip().replace(",", ";") or "mark")
    threading.Thread(target=read_notes, daemon=True).start()

    print(f"Recording to {path}")
    print("Type a note + Enter to mark an event (e.g. plugged). Ctrl+C to stop.\n")
    start = time.monotonic()
    last_sync = start
    rows = 0
    try:
        while True:
            now = time.monotonic()
            c, b, a = node.charger, node.battery, node.analog
            usbc = a[USBC_CH] * USBC_RATIO if a and len(a) > USBC_CH and not math.isnan(a[USBC_CH]) else None
            jack = a[JACK_CH] * JACK_RATIO if a and len(a) > JACK_CH and not math.isnan(a[JACK_CH]) else None
            with lock:
                note = " | ".join(notes)
                notes.clear()
            row = [datetime.now().strftime("%H:%M:%S.%f")[:-3], f"{now - start:.1f}", node.mode,
                   fmt(c[0] if c else None), fmt(c[1] if c else None),
                   fmt(b[0] if b else None), fmt(b[1] if b else None),
                   fmt(usbc, 2), fmt(jack, 2),
                   fmt(now - node.charger_at if c else None, 1),
                   fmt(now - node.battery_at if b else None, 1),
                   fmt(now - node.analog_at if a else None, 1), note]
            fh.write(",".join(row) + "\n")
            rows += 1
            if now - last_sync >= 1.0:
                fh.flush()
                os.fsync(fh.fileno())
                last_sync = now
                print(f"\r{now - start:7.0f}s  USB-C in {fmt(usbc, 2):>6} V   charger {fmt(c[0] if c else None):>6} A"
                      f" @ {fmt(c[1] if c else None, 2):>5} V   battery {fmt(b[1] if b else None, 2):>5} V"
                      f" {fmt(b[0] if b else None):>6} A   [{node.mode}]   ", end="", flush=True)
                if note and note != "start":
                    print(f"\n  marked: {note}")
            time.sleep(max(0.0, 1.0 / RATE_HZ - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        fh.flush()
        os.fsync(fh.fileno())
        fh.close()
        if keep_awake:
            set_idle(IDLE_DEFAULT)
        print(f"\n\nSaved {rows} rows ({(time.monotonic() - start) / 60:.1f} min) to {path}")
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
