"""
Centre the front wheels, without ROS running.

The systemd unit runs this as ExecStopPost, so the wheels are centred
whenever the stack stops -- crash included. A dead process leaves the servo
holding its last angle, and the next start would begin mid-turn. Also handy
by hand after a crash:

    ros2 run walle_hardware steering_centre

Reads the centre pulse the same way the base node does: the YAML parameter
file, then calibration.json on top.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import yaml

from . import calibration
from .drivers import i2c, pca9685


def default_params() -> Path | None:
    try:
        from ament_index_python.packages import get_package_share_directory
        return Path(get_package_share_directory("walle_bringup")) / "config" / "walle.yaml"
    except Exception:
        return None


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Centre the steering servo.")
    parser.add_argument("--params", type=Path, default=default_params(),
                        help="ROS parameter file (default: walle_bringup's walle.yaml)")
    args, _ = parser.parse_known_args(argv)

    base = {}
    if args.params and args.params.exists():
        loaded = yaml.safe_load(args.params.read_text()) or {}
        base = (loaded.get("base") or loaded.get("/base") or {}).get("ros__parameters", {})
    steering = base.get("steering", {})
    channel = int(steering.get("channel", 3))
    centre = float(steering.get("center_us", 1610.0))
    saved = calibration.read().get("steering", {})
    if 900 <= float(saved.get("center_us", 0) or 0) <= 2100:
        centre = float(saved["center_us"])

    i2c.configure(int(base.get("i2c_bus", 1)))
    try:
        pwm = pca9685.device(int(base.get("pca9685_address", 0x5F)),
                             int(base.get("pwm_frequency", 50)))
        pwm.set_pulse_us(channel, centre)
    except OSError as exc:
        print(f"could not centre steering: {exc}", file=sys.stderr)
        return 1
    print(f"steering centred: channel {channel}, {centre:.0f} us")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
