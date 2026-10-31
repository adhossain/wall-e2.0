"""
The autonomous modes: avoid, keepDistance, steady.

Only one runs at a time; starting a new one stops the previous one and
leaves the car stopped. The original Adeept code could leave a behaviour
driving after you switched modes, which is how a robot ends up under the
sofa.

Everything here drives through /cmd_drive, so the base node's cliff and
collision guards apply on top of the checks below -- these checks decide
what the behaviour WANTS, the base node decides what is ALLOWED. While a
mode is active the last command is republished at 10 Hz; if this node dies
the base node's watchdog stops the car within half a second.

Mode in on /behaviour/mode (std_msgs/String): none | avoid | keepDistance |
steady. Status out on ~/status.

This chassis cannot turn in place. "Looking around" is done with the lidar,
which sees every direction at once, and getting out of a dead end is a
three-point turn: reverse on one lock, forward on the other.
"""

from __future__ import annotations

import json
import math
import threading
import time

from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan, Range
from std_msgs.msg import String

from walle_hardware.node_util import (LATCHED, OK, SENSOR, StatusPublisher, declare, run,
                                     watch_static_yaw)
from walle_hardware.scan_geometry import nearest_in_sector, robot_points
from walle_interfaces.msg import CliffState, DriveCommand, GimbalCommand

MODES = ("none", "avoid", "keepDistance", "steady")

DEFAULTS = {
    "turn_fraction": 0.6,
    "cliff_check": True,             # False only if the cliff sensor is removed
    "cliff_backup_s": 0.6,
    "rear_sonar": True,
    "range_stale_s": 1.0,
    "scan_stale_s": 0.5,
    "lidar_max_range_m": 12.0,
    "lidar_rear_overhang_m": 0.16,
    "base_frame_id": "base_link",
    # avoid
    "avoid.speed": 32.0,
    "avoid.slow_speed": 22.0,
    "avoid.clear_cm": 55.0,
    "avoid.slow_cm": 35.0,
    "avoid.stop_cm": 22.0,
    "avoid.sector_deg": 45.0,
    "avoid.sector_width_deg": 30.0,
    "avoid.fan_deg": 75,
    "avoid.fan_step_deg": 15,
    "avoid.fan_width_deg": 20.0,
    "avoid.commit_s": 3.0,
    "avoid.reverse_s": 1.2,
    "avoid.reverse_max_s": 4.0,
    "avoid.forward_s": 1.2,
    "avoid.steer_fraction": 1.0,
    "avoid.rear_stop_cm": 15.0,
    # keepDistance
    "keep.distance_cm": 35.0,
    "keep.tolerance_cm": 6.0,
    "keep.min_speed": 20.0,
    "keep.max_speed": 45.0,
    # steady
    "steady.tilt_speed": 200.0,
}


class BehavioursNode(Node):
    def __init__(self) -> None:
        super().__init__("behaviours")
        self.p = declare(self, DEFAULTS)
        self.add_on_set_parameters_callback(self._on_params)
        self.mode = "none"
        self.detail = ""
        self.distance_cm: float | None = None
        self._lock = threading.RLock()
        self._wake = threading.Event()
        self._running = True
        self.command = (0.0, 0.0)
        self._steady_base = None
        self._commit_side: str | None = None
        self._commit_until = 0.0
        self._failed_turns = 0

        # sensor caches: (message, monotonic receipt time)
        self.ranges = {"front": None, "rear": None}
        self.cliff = None
        self.scan = None
        self.imu = None
        self.base = ({}, 0.0)
        self.sonar = ({}, 0.0)
        self.gimbal = ({}, 0.0)
        self.laser_yaw: dict[str, float] = {}
        watch_static_yaw(self, self.p.base_frame_id,
                         lambda frame, yaw: self.laser_yaw.__setitem__(frame, yaw))

        self.drive_pub = self.create_publisher(DriveCommand, "/cmd_drive", 10)
        self.gimbal_pub = self.create_publisher(GimbalCommand, "/gimbal/cmd", 10)
        self.status = StatusPublisher(self, "behaviour engine")
        self.create_subscription(String, "/behaviour/mode", lambda m: self.start_mode(m.data), 10)
        # Sensor streams only while a mode runs: an idle engine taking ~150
        # messages a second into Python cost half a core for nothing.
        self.sensor_subs: list = []
        self.create_timer(0.2, self._reconcile_sensors)
        self.create_subscription(String, "/base/status", lambda m: self._json("base", m), LATCHED)
        self.create_subscription(String, "/sonar/status", lambda m: self._json("sonar", m), LATCHED)
        self.create_subscription(String, "/gimbal/status", lambda m: self._json("gimbal", m), LATCHED)
        self.create_timer(0.1, self._republish)
        self.create_timer(0.5, self._publish_status)
        threading.Thread(target=self._loop, name="behaviours", daemon=True).start()

    def _on_params(self, params) -> SetParametersResult:
        """Live tuning, and the console's temporary cliff-guard switch."""
        for param in params:
            setattr(self.p, param.name.replace(".", "_"), param.value)
        return SetParametersResult(successful=True)

    def _reconcile_sensors(self) -> None:
        """Subscribe or unsubscribe on the executor thread; start_mode can
        also run on the worker thread."""
        wanted = self.mode != "none"
        if wanted and not self.sensor_subs:
            self.sensor_subs = [
                self.create_subscription(Range, "/range/front",
                                         lambda m: self._cache("front", m), SENSOR),
                self.create_subscription(Range, "/range/rear",
                                         lambda m: self._cache("rear", m), SENSOR),
                self.create_subscription(CliffState, "/cliff/state", self._on_cliff, SENSOR),
                self.create_subscription(LaserScan, "/scan_filtered", self._on_scan, SENSOR),
                self.create_subscription(Imu, "/imu/data", self._on_imu, SENSOR),
            ]
        elif not wanted and self.sensor_subs:
            for sub in self.sensor_subs:
                self.destroy_subscription(sub)
            self.sensor_subs = []
            # Never let a later mode start on minutes-old readings.
            self.ranges = {"front": None, "rear": None}
            self.cliff = self.scan = self.imu = None

    # -- caches --------------------------------------------------------------
    def _cache(self, which: str, msg: Range) -> None:
        self.ranges[which] = (msg, time.monotonic())

    def _on_cliff(self, msg: CliffState) -> None:
        self.cliff = (msg, time.monotonic())

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = (msg, time.monotonic())

    def _on_imu(self, msg: Imu) -> None:
        self.imu = (msg, time.monotonic())

    def _json(self, which: str, msg: String) -> None:
        try:
            setattr(self, which, (json.loads(msg.data), time.monotonic()))
        except ValueError:
            pass

    # -- sensor views, in the old firmware's terms ---------------------------
    def range_cm(self, which: str = "front") -> float | None:
        """Trusted distance or None. +inf (no echo) is None here too, as it
        was in the old firmware: a behaviour never drives on a guess."""
        cached = self.ranges[which]
        if cached is None or time.monotonic() - cached[1] > self.p.range_stale_s:
            return None
        value = cached[0].range
        return value * 100.0 if math.isfinite(value) else None

    def range_fault(self, which: str = "front") -> str:
        side = self.sonar[0].get(which, {})
        return side.get("fault") or "waiting for ultrasonic"

    def cliff_safe(self) -> bool:
        """True only when the sensor is working and sees floor. Fails closed."""
        if not self.p.cliff_check:
            return True
        if self.cliff is None or time.monotonic() - self.cliff[1] > 0.5:
            return False
        msg = self.cliff[0]
        if msg.bypassed:
            return True
        latched = self.base[0].get("cliff", {}).get("latched", False)
        return msg.healthy and not (msg.detected or msg.below or latched)

    def cliff_detail(self) -> str:
        if self.cliff is None:
            return "cliff sensor silent"
        msg = self.cliff[0]
        return "cliff ahead" if msg.detected else (msg.fault or "cliff latch held")

    def stalled(self) -> bool:
        base, received = self.base
        return bool(base.get("stalled")) and time.monotonic() - received < 1.0

    def blocked_reason(self) -> str:
        return self.base[0].get("motors", {}).get("refused", "")

    def lidar_available(self) -> bool:
        return self.scan is not None and time.monotonic() - self.scan[1] <= self.p.scan_stale_s

    def nearest(self, centre: float, half: float) -> float | None:
        """Nearest lidar return in a robot-bearing sector, metres, or None."""
        if not self.lidar_available():
            return None
        yaw = self.laser_yaw.get(self.scan[0].header.frame_id)
        if yaw is None:
            return None
        return nearest_in_sector(robot_points(self.scan[0], yaw), centre, half)

    # -- driving -------------------------------------------------------------
    def drive(self, speed: float, steer: float = 0.0) -> None:
        with self._lock:
            self.command = (float(speed), float(steer))
        self._publish_drive()

    def stop(self) -> None:
        """Brake. The wheels stay pointed where they were: centring on every
        stop would twitch them mid-manoeuvre."""
        self.drive(0.0, self.command[1])

    def _publish_drive(self) -> None:
        speed, steer = self.command
        msg = DriveCommand(speed=speed, steer=steer, source=self.mode)
        msg.header.stamp = self.get_clock().now().to_msg()
        self.drive_pub.publish(msg)

    def _republish(self) -> None:
        if self.mode != "none":
            self._publish_drive()

    def turn(self, speed: float, side: str) -> None:
        fraction = {"left": self.p.turn_fraction, "right": -self.p.turn_fraction}.get(side, 0.0)
        self.drive(speed, fraction)

    # -- control -------------------------------------------------------------
    def start_mode(self, mode: str) -> bool:
        mode = mode.strip()
        if mode not in MODES:
            self.get_logger().warning(f"unknown behaviour: {mode}")
            return False
        with self._lock:
            if mode == self.mode:
                return True
            previous = self.mode
            self.mode = mode
            self.detail = ""
            self._steady_base = None
            self._commit_side = None
            self._failed_turns = 0
        if previous != "none" or mode != "none":
            self.command = (0.0, 0.0)
            self._publish_drive()
        if mode != "none":
            self._wake.set()
        self.get_logger().info(f"behaviour: {mode}")
        return True

    def _loop(self) -> None:
        while self._running:
            mode = self.mode
            if mode == "none":
                self._wake.wait(0.2)
                self._wake.clear()
                continue
            try:
                handler = getattr(self, f"_step_{mode}", None)
                if handler:
                    handler()
                else:
                    time.sleep(0.1)
            except Exception as exc:
                self.get_logger().warning(f"behaviour {mode} failed: {exc}")
                self.detail = str(exc)
                self.start_mode("none")

    # -- shared movement helpers ---------------------------------------------
    def _lidar_behind_cm(self) -> float | None:
        if not self.lidar_available():
            return None
        nearest = self.nearest(180.0, self.p.avoid_sector_width_deg)
        if nearest is None:
            return self.p.lidar_max_range_m * 100.0         # nothing in range
        return max(0.0, nearest - self.p.lidar_rear_overhang_m) * 100.0

    def _behind_cm(self) -> float | None:
        """Rear clearance: the rear sonar, or the lidar when the sonar has
        dropped out (it is intermittent on this car). Refusing to reverse
        without the sonar stranded the robot -- the three-point turn needs
        reverse -- and the lidar sees behind too."""
        behind = self.range_cm("rear") if self.p.rear_sonar else None
        return behind if behind is not None else self._lidar_behind_cm()

    def _back_off(self, speed: float, seconds: float, steer: float = 0.0) -> bool:
        self.drive(-abs(speed), steer)
        deadline = time.time() + seconds
        while time.time() < deadline and self.mode != "none":
            behind = self._behind_cm()
            if behind is None or behind <= self.p.avoid_rear_stop_cm:
                self.stop()
                self.detail = "something behind" if behind is not None else "nothing can see behind"
                return False
            time.sleep(0.02)
        self.stop()
        return True

    def _creep(self, speed: float, seconds: float, floor_cm: float) -> bool:
        """Drive forward, checking every 20 ms rather than once before a
        blind burst of driving. False the instant something comes close."""
        self.drive(speed, 0.0)
        deadline = time.time() + seconds
        while time.time() < deadline:
            if self.stalled():
                self.stop()
                self.detail = "stuck -- something no sensor can see"
                return False
            if not self.cliff_safe():
                self.stop()
                self.detail = self.cliff_detail()
                return False
            distance = self.range_cm()
            if distance is None or distance <= floor_cm:
                self.stop()
                return False
            time.sleep(0.02)
        return True

    def _best_gap(self) -> tuple[float, float]:
        """(bearing, clearance_cm) of the most open direction ahead.

        A fan of probes, not a left/right pair: the open way out is often not
        at +/-45. Among the directions that are actually clear, take the one
        closest to straight ahead -- taking the roomiest instead let ties
        ("nothing in range" ties constantly) turn the robot hard right away
        from a gap 15 degrees to its left.
        """
        if not self.lidar_available():
            return 0.0, 0.0
        far = self.p.lidar_max_range_m
        readings = []
        step = int(self.p.avoid_fan_step_deg)
        for bearing in range(-int(self.p.avoid_fan_deg), int(self.p.avoid_fan_deg) + 1, step):
            found = self.nearest(float(bearing), self.p.avoid_fan_width_deg)
            readings.append((float(bearing), far if found is None else found))
        good = [(b, r) for b, r in readings if r >= self.p.avoid_clear_cm / 100.0]
        if good:
            bearing, reach = min(good, key=lambda item: abs(item[0]))
        else:
            bearing, reach = max(readings, key=lambda item: item[1])   # boxed in
        return bearing, reach * 100.0

    def _reverse_until_clear(self, steer: float) -> bool:
        """Reverse on lock until the way ahead opens or the rear fills up.
        How long depends on how deep into the corner it got, so it is
        measured rather than assumed: a fixed 1.2 s leg backed up ~15 cm and
        the car sat oscillating in front of the same wall."""
        self.drive(-abs(self.p.avoid_slow_speed), steer)
        started = time.time()
        moved = False
        while time.time() - started < self.p.avoid_reverse_max_s and self.mode == "avoid":
            behind = self._behind_cm()
            if behind is not None and behind <= self.p.avoid_rear_stop_cm:
                break
            moved = True
            if time.time() - started >= self.p.avoid_reverse_s:
                ahead = self.nearest(0.0, 25.0)
                if ahead is None or ahead * 100.0 > self.p.avoid_clear_cm:
                    break
            time.sleep(0.02)
        self.stop()
        self.detail = f"reversed {time.time() - started:.1f} s to swing clear"
        return moved

    def _turn_toward(self, side: str) -> None:
        """Three-point turn. A car rotates one way going forward and the
        other going back for the same lock, so the legs use OPPOSITE lock and
        both swing the nose the same way."""
        toward = self.p.avoid_steer_fraction * (1.0 if side == "left" else -1.0)
        if not self._reverse_until_clear(-toward):
            self.detail = "no room behind to turn"
            self._failed_turns += 1
            self._commit_side = None
            return
        self.drive(self.p.avoid_slow_speed, toward)
        deadline = time.time() + self.p.avoid_forward_s
        time.sleep(0.15)          # let the base node's status catch up
        while time.time() < deadline and self.mode == "avoid":
            if not self.cliff_safe() or self.blocked_reason():
                break
            time.sleep(0.02)
        self.drive(0.0, 0.0)
        ahead = self.nearest(0.0, 25.0)
        if ahead is None or ahead * 100.0 > self.p.avoid_stop_cm:
            self._failed_turns = 0
        else:
            self._failed_turns += 1
            if self._failed_turns >= 3:
                # Three goes that way and still boxed in: try the other.
                self._commit_side = "right" if side == "left" else "left"
                self._commit_until = time.time() + self.p.avoid_commit_s
                self._failed_turns = 0

    # -- modes ---------------------------------------------------------------
    def _step_avoid(self) -> None:
        distance = self.range_cm()
        self.distance_cm = distance

        # A drop outranks an obstacle: a wall is a scratch, a table edge is
        # the end of the robot.
        if not self.cliff_safe():
            self.stop()
            if self.cliff is not None and self.cliff[0].detected:
                self.detail = "cliff -- backing away"
                self._back_off(self.p.avoid_slow_speed, self.p.cliff_backup_s)
            else:
                self.detail = self.cliff_detail()
                time.sleep(0.4)
            return

        if distance is None:
            # An unhealthy sonar reports open space; guessing means driving
            # into whatever is actually there.
            self.detail = self.range_fault()
            self.stop()
            time.sleep(0.4)
            return

        if distance <= self.p.avoid_stop_cm:
            self.detail = f"backing up ({distance:.0f} cm)"
            self.stop()
            self._back_off(self.p.avoid_speed, 0.5)
            time.sleep(0.2)
        elif distance >= self.p.avoid_clear_cm:
            self.detail = f"clear ({distance:.0f} cm)"
            if self._creep(self.p.avoid_speed, 0.25, self.p.avoid_slow_cm):
                return
            self.detail = self.detail if self.detail.startswith(("stuck", "cliff")) else "obstacle ahead"
        else:
            self.detail = f"slowing ({distance:.0f} cm)"
            if self._creep(self.p.avoid_slow_speed, 0.2, self.p.avoid_stop_cm):
                return

        self.stop()
        bearing, clearance = self._best_gap()
        if clearance == 0.0:
            self.detail = "no lidar -- backing off"
            self._back_off(self.p.avoid_slow_speed, 0.6)
            return
        now = time.time()
        if self._commit_side and now < self._commit_until:
            side = self._commit_side            # see it through, do not dither
        else:
            side = "left" if bearing > 0 else "right"
            self._commit_side = side
            self._commit_until = now + self.p.avoid_commit_s
        self.detail = f"gap {clearance:.0f} cm at {bearing:+.0f} deg, going {side}"
        self._turn_toward(side)
        time.sleep(0.15)

    def _step_keepDistance(self) -> None:
        distance = self.range_cm()
        self.distance_cm = distance
        if distance is None:
            self.detail = self.range_fault()
            self.stop()
            time.sleep(0.4)
            return
        error = distance - self.p.keep_distance_cm
        if abs(error) <= self.p.keep_tolerance_cm:
            self.detail = f"holding at {distance:.0f} cm"
            self.stop()
        elif error > 0:
            # Proportional and capped, so it eases in rather than charging.
            speed = min(self.p.keep_max_speed, self.p.keep_min_speed + error * 1.1)
            if not self.cliff_safe():
                self.stop()
                self.detail = "cliff ahead"
                time.sleep(0.2)
                return
            self.detail = f"closing ({distance:.0f} cm)"
            self.drive(speed, 0.0)
        else:
            speed = min(self.p.keep_max_speed, self.p.keep_min_speed + (-error) * 1.4)
            behind = self.range_cm("rear")
            if self.p.rear_sonar and (behind is None or behind <= self.p.avoid_rear_stop_cm):
                self.stop()
                self.detail = "something behind"
                time.sleep(0.2)
                return
            self.detail = f"backing off ({distance:.0f} cm)"
            self.drive(-speed, 0.0)
        time.sleep(0.05)

    def _step_steady(self) -> None:
        """Hold the camera level against the chassis pitch."""
        if self.imu is None or time.monotonic() - self.imu[1] > 0.5:
            self.detail = "no IMU data"
            self.start_mode("none")
            return
        q = self.imu[0].orientation
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x)))))
        if self._steady_base is None:
            self._steady_base = float(self.gimbal[0].get("servos", {}).get("tilt", 90.0))
        target = self._steady_base - pitch
        self.gimbal_pub.publish(GimbalCommand(mode=GimbalCommand.MOVE, pan=math.nan,
                                              tilt=float(target),
                                              speed=float(self.p.steady_tilt_speed)))
        self.detail = f"pitch {pitch:+.1f} deg"
        time.sleep(0.04)

    def _publish_status(self) -> None:
        self.status.publish({"mode": self.mode, "detail": self.detail,
                             "distance": self.distance_cm}, OK, self.mode)

    def shutdown(self) -> None:
        self._running = False
        self._wake.set()


def main(args=None) -> None:
    run(BehavioursNode, args)


if __name__ == "__main__":
    main()
