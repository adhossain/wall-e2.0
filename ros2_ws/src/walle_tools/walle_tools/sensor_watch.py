"""Live one-line readout of every sensor, for aiming and bench checks.

Replaces the old cliff_live, sonar_check and enc_watch tools in one:

    ros2 run walle_tools sensor_watch       (with the robot stack running)
"""

from __future__ import annotations

import math
import time

from sensor_msgs.msg import BatteryState, Imu, Range

from walle_interfaces.msg import CliffState

from .common import finish, start


def fmt_range(msg) -> str:
    if msg is None:
        return "  --  "
    if math.isinf(msg.range):
        return "noecho"
    if math.isnan(msg.range):
        return " fault"
    return f"{msg.range * 100:5.1f}cm"


def main() -> None:
    node = start("sensor_watch")
    node.watch("/range/front", Range)
    node.watch("/range/rear", Range)
    node.watch("/cliff/state", CliffState)
    node.watch("/imu/data", Imu)
    node.watch("/battery", BatteryState, sensor=False)
    node.watch_status("base")
    print("front    rear     cliff            battery  gyro-z   encoders L/R      refused")
    try:
        while True:
            latest = dict(node.latest)
            cliff = latest.get("/cliff/state")
            cliff_text = "   --   " if cliff is None else (
                f"{cliff.voltage:5.3f}V {'CLIFF' if cliff.detected else ('low' if cliff.below else 'ok')}"
                f"{' BYPASS' if cliff.bypassed else ''}")
            battery = latest.get("/battery")
            imu = latest.get("/imu/data")
            base = latest.get("/base/status", {})
            counts = base.get("encoders", {}).get("counts", {})
            print(f"\r{fmt_range(latest.get('/range/front'))}  {fmt_range(latest.get('/range/rear'))}  "
                  f"{cliff_text:<15}  {battery.voltage if battery else 0:5.2f}V  "
                  f"{math.degrees(imu.angular_velocity.z) if imu else 0:+6.2f}  "
                  f"{counts.get('left', '-'):>7}/{counts.get('right', '-'):<7}  "
                  f"{base.get('motors', {}).get('refused', '')[:40]:<40}", end="", flush=True)
            time.sleep(0.1)
    except KeyboardInterrupt:
        print()
    finally:
        finish(node)


if __name__ == "__main__":
    main()
