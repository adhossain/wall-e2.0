"""
Measured values that override the YAML parameters at node start-up.

Written by the web UI (steering pulses, camera home pose) and by the
calibration tools (lidar self mask, cliff threshold, IMU level offsets),
read by the nodes when they start. Data, not source: re-measuring never
means editing code or YAML.

Lives at ~/.walle/calibration.json (override with WALLE_CONFIG_DIR). The
old firmware's ~/.rasptank/calibration.json is deliberately NOT read: the
sensors were remounted for the ROS2 build, and docs/ros2-migration.md says
every positional value in it has to be measured again.

Keys:
    steering    {center_us, left_lock_us, right_lock_us,
                 left_lock_deg, right_lock_deg}
    servo_home  {"<channel>": degrees}
    lidar_mask  {step_deg, radii_m: [...]}
    cliff       {threshold_v}
    imu         {pitch_offset_deg, roll_offset_deg}
"""

from __future__ import annotations

import json
import os
from pathlib import Path


def config_dir() -> Path:
    return Path(os.environ.get("WALLE_CONFIG_DIR", Path.home() / ".walle"))


def calibration_file() -> Path:
    return config_dir() / "calibration.json"


def read() -> dict:
    """The saved file as-is. Savers start from this and change one section,
    so saving the steering never throws away the lidar mask."""
    try:
        with open(calibration_file(), "r", encoding="utf-8") as handle:
            data = json.load(handle)
            return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def save(data: dict) -> Path:
    path = calibration_file()
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(data, handle, indent=2)
    tmp.replace(path)
    return path


def update(section: str, values: dict) -> Path:
    data = read()
    data[section] = values
    return save(data)
