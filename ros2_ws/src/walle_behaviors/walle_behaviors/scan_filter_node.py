"""
/scan -> /scan_filtered with the robot's own mast, camera and wiring removed.

A per-bearing radius, not one number: the structure reaches 7 cm at some
bearings and 22 cm at others. One small radius and the robot reads itself
as an obstacle and refuses to move; one large radius and whole sectors go
blind, which made obstacle avoidance steer into a wall rather than the gap
beside it.

The mask is measured by walle_tools' lidar_mask, in clear space, with the
camera gimbal swept through its range (moving the camera invalidated the
mask once already), and stored in calibration.json -> lidar_mask. The old
firmware's mask is NOT carried over: the mast layout changed for the ROS2
build. Until it is re-measured every bearing uses self_radius_m.

laser_filters has nothing that masks by range per bearing (its angular
filters drop whole sectors regardless of range), so this is a small node of
its own. Masked returns become NaN -- invalid, not "clear to max range".
"""

from __future__ import annotations

import math

from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

from walle_hardware import calibration
from walle_hardware.node_util import OK, SENSOR, WARN, StatusPublisher, declare, run
from walle_hardware.scan_geometry import SelfMask, wrap180

DEFAULTS = {
    "self_radius_m": 0.22,
    "base_frame_id": "base_link",
    "status_hz": 0.5,
}


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanFilterNode(Node):
    def __init__(self) -> None:
        super().__init__("scan_filter")
        self.p = declare(self, DEFAULTS)
        saved = calibration.read().get("lidar_mask", {})
        self.mask = SelfMask(self.p.self_radius_m, saved.get("step_deg", 5.0),
                             saved.get("radii_m"))
        if self.mask.measured:
            self.get_logger().info(f"lidar self mask: {len(self.mask.radii)} bearings "
                                   f"from {calibration.calibration_file()}")
        else:
            self.get_logger().warning(
                f"no measured lidar self mask -- masking {self.p.self_radius_m:.2f} m all "
                "round, which blinds nearby sectors. Run: ros2 run walle_tools lidar_mask")
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.laser_yaw = {}
        self.masked = 0
        self.pub = self.create_publisher(LaserScan, "/scan_filtered", SENSOR)
        self.status = StatusPublisher(self, "lidar self mask")
        self.create_subscription(LaserScan, "/scan", self._on_scan, SENSOR)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _yaw_for(self, frame: str) -> float | None:
        if frame not in self.laser_yaw:
            try:
                t = self.tf_buffer.lookup_transform(self.p.base_frame_id, frame, Time())
            except Exception:
                return None
            self.laser_yaw[frame] = _yaw(t.transform.rotation)
        return self.laser_yaw[frame]

    def _on_scan(self, msg: LaserScan) -> None:
        yaw = self._yaw_for(msg.header.frame_id)
        if yaw is None:
            # Without the transform the bearings are unknown, so the mask
            # cannot be placed. Mask by the largest radius rather than guess.
            radius = max(self.mask.radii) if self.mask.measured else self.mask.fallback_m
            ranges = [r if not (math.isfinite(r) and r < radius) else math.nan
                      for r in msg.ranges]
        else:
            ranges = list(msg.ranges)
            angle = msg.angle_min + yaw
            for i, r in enumerate(ranges):
                if math.isfinite(r) and r < self.mask.radius(wrap180(math.degrees(angle))):
                    ranges[i] = math.nan
                angle += msg.angle_increment
        self.masked = sum(1 for a, b in zip(msg.ranges, ranges) if math.isfinite(a) and math.isnan(b))
        msg.ranges = ranges
        self.pub.publish(msg)

    def _publish_status(self) -> None:
        status = {"mask_measured": self.mask.measured, "fallback_m": self.mask.fallback_m,
                  "masked_points": self.masked,
                  "laser_yaw_deg": {k: round(math.degrees(v), 1) for k, v in self.laser_yaw.items()}}
        self.status.publish(status, OK if self.mask.measured else WARN,
                            "measured mask" if self.mask.measured
                            else "no measured mask: using the fallback radius")


def main(args=None) -> None:
    run(ScanFilterNode, args)


if __name__ == "__main__":
    main()
