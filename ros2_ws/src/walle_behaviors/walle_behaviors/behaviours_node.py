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
                                      slow_when_asleep,
                                     watch_static_yaw)
from walle_hardware.scan_geometry import nearest_in_sector, robot_points
from walle_interfaces.msg import CliffState, DriveCommand, GimbalCommand

from .path_plan import clearances, gentlest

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
    # Path planning (lidar): every steering angle is swept along its path the
    # way the base node's guard does, and the gentlest clear one is driven.
    "avoid.lookahead_m": 0.6,
    # Sonar echo the lidar cannot see (mesh, glass, anything low): plan as if
    # a wall of this width stood across the front at the sonar's distance.
    "avoid.sonar_wall_half_m": 0.30,
    "avoid.front_sonar_x_m": 0.20,       # sonar face ahead of the rear axle (URDF)
    "avoid.rear_sonar_x_m": -0.01,       # rear sonar face (URDF): just behind the axle
    "avoid.reverse_need_cm": 12.0,
    "avoid.reverse_min_s": 0.4,          # then re-plan forward every 0.1 s
    "avoid.wiggle_need_cm": 15.0,        # forward room accepted once reversing has stalled
    # Backing out at slow_speed (22) on full lock stalled on a rubber mat
    # every time; reversing by hand at 55 went straight out. Reverse firmer.
    "avoid.reverse_speed": 40.0,
    # Reverse stalled against something low (a mat edge): nudge this far
    # forward for a run-up, then reverse again -- what got it out by hand.
    "avoid.nudge_max_cm": 4.0,
    "avoid.nudge_speed": 30.0,
    "avoid.front_sonar_setback_cm": 1.5,
    "avoid.rear_sonar_setback_cm": 3.5,
    "avoid.echo_band_cm": 2.5,           # matches the base node's floor-echo band
    "avoid.probe_every_s": 3.0,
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
        self.command = (0.0, 0.0, 0.0)          # speed, steer, nudge metres
        self._steady_base = None
        self._commit_side: str | None = None
        self._commit_until = 0.0
        self._forward_blocked_until = 0.0
        self._reverse_stalled_until = 0.0
        self._reverse_stalled_steer: float | None = None
        self._stalled_backouts = 0
        self._probed_at = {"front": 0.0, "rear": 0.0}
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
        self.buzzer_pub = self.create_publisher(String, "/buzzer/command", 10)
        self.status = StatusPublisher(self, "behaviour engine")
        self.create_subscription(String, "/behaviour/mode", lambda m: self.start_mode(m.data), 10)
        # Sensor streams only while a mode runs: an idle engine taking ~150
        # messages a second into Python cost half a core for nothing.
        self.sensor_subs: list = []
        slow_when_asleep(self, self.create_timer(0.2, self._reconcile_sensors), 1.0)
        self.create_subscription(String, "/base/status", lambda m: self._json("base", m), LATCHED)
        self.create_subscription(String, "/sonar/status", lambda m: self._json("sonar", m), LATCHED)
        self.create_subscription(String, "/gimbal/status", lambda m: self._json("gimbal", m), LATCHED)
        slow_when_asleep(self, self.create_timer(0.1, self._republish), 1.0)
        slow_when_asleep(self, self.create_timer(0.5, self._publish_status), 2.0)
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

    def sonar_view(self, which: str) -> float | None:
        """What a sonar means for planning, in cm. No echo, or a reading the
        base node has shown to be the floor (a rubber mat), is "far" -- but
        only while the lidar is looking, so a blind car never drives on a
        guess. None when nothing trustworthy is known."""
        cached = self.ranges[which]
        if cached is None or time.monotonic() - cached[1] > self.p.range_stale_s:
            return None
        value = cached[0].range
        far = self.p.lidar_max_range_m * 100.0 if self.lidar_available() else None
        if math.isnan(value):
            return None
        if math.isinf(value):
            return far
        cm = value * 100.0
        echo = (self.base[0].get("floor_echo") or {}).get(which)
        if echo is not None and abs(cm - echo) <= self.p.avoid_echo_band_cm:
            return far
        return cm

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
    def drive(self, speed: float, steer: float = 0.0, nudge_m: float = 0.0) -> None:
        with self._lock:
            self.command = (float(speed), float(steer), float(nudge_m))
        self._publish_drive()

    def stop(self) -> None:
        """Brake. The wheels stay pointed where they were: centring on every
        stop would twitch them mid-manoeuvre."""
        self.drive(0.0, self.command[1])

    def _publish_drive(self) -> None:
        speed, steer, nudge = self.command
        msg = DriveCommand(speed=speed, steer=steer, source=self.mode, max_travel_m=nudge)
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
            self._stalled_backouts = 0
        if previous != "none" or mode != "none":
            self.command = (0.0, 0.0, 0.0)          # speed, steer, nudge metres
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

    def _creep(self, speed: float, seconds: float, floor_cm: float | None,
               steer: float = 0.0) -> bool:
        """Drive forward, checking every 20 ms rather than once before a
        blind burst of driving. False the instant something comes close.
        floor_cm None: no sonar check -- it looks straight ahead, not where
        a turn is going."""
        self.drive(speed, steer)
        deadline = time.time() + seconds
        while time.time() < deadline:
            if self.stalled():
                self.stop()
                self.detail = "stuck -- something no sensor can see"
                return False
            # The base node sees more than this distance does: the lidar
            # sweeps the whole body along its path, the sonar is one narrow
            # beam. Creeping on while it refuses left the car wedged against
            # a corner, "slowing (26 cm)" forever. A refusal is an obstacle.
            refused = self.blocked_reason()
            if refused:
                self.stop()
                self.detail = f"blocked: {refused}"
                return False
            if not self.cliff_safe():
                self.stop()
                self.detail = self.cliff_detail()
                return False
            if floor_cm is not None:
                distance = self.sonar_view("front")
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
            if time.time() - started > 0.3 and self.blocked_reason():
                break                           # the base will not reverse here either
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
        distance = self.sonar_view("front")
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

        if self._step_avoid_planned(distance):
            return
        self._step_avoid_fallback(distance)

    # -- path planning -------------------------------------------------------
    def _path_table(self, forward: bool, candidates=None, sonar_cm: float | None = None):
        """[(fraction, clear_cm)] per steering, or None if the lidar or the
        base node's geometry is not available. sonar_cm adds the front
        sonar's echo as a wall across the front."""
        geometry = self.base[0].get("geometry")
        if not geometry or not self.lidar_available():
            return None
        yaw = self.laser_yaw.get(self.scan[0].header.frame_id)
        if yaw is None:
            return None
        points = robot_points(self.scan[0], yaw)
        if sonar_cm is not None and sonar_cm <= self.p.avoid_clear_cm:
            x = (self.p.avoid_front_sonar_x_m + sonar_cm / 100.0 if forward
                 else self.p.avoid_rear_sonar_x_m - sonar_cm / 100.0) - geometry["lidar_x_m"]
            half = self.p.avoid_sonar_wall_half_m
            for i in range(int(half * 100) * 2 + 1):
                y = -half + i / 100.0
                points.append((math.degrees(math.atan2(y, x)), math.hypot(x, y)))
        if candidates is None:
            return clearances(points, forward, geometry, self.p.avoid_lookahead_m)
        return clearances(points, forward, geometry, self.p.avoid_lookahead_m, candidates)

    def _prefer_side(self) -> int:
        if self._commit_side and time.time() < self._commit_until:
            return 1 if self._commit_side == "left" else -1
        return 0

    def _commit(self, fraction: float) -> None:
        side = "left" if fraction > 0 else "right"
        if side != self._commit_side or time.time() >= self._commit_until:
            self._commit_side = side
            self._commit_until = time.time() + self.p.avoid_commit_s

    def _forward_plan(self, distance: float | None):
        table = self._path_table(True, sonar_cm=distance)
        if table is None:
            return None, None
        # The lidar sees through mesh and glass and passes over anything low;
        # the sonar does not. Sonar inside the stop distance, or the base node
        # having just refused the last plan, means no forward path at any
        # steering -- the guard refuses them all. Retrying the refused plan
        # had the car nudging a screen door a thousand times.
        if (distance is not None and distance <= self.p.avoid_stop_cm) \
                or time.time() < self._forward_blocked_until:
            return None, table
        lock = self.base[0]["geometry"]["lock_deg"]
        choice = gentlest(table, self.p.avoid_slow_cm, self._prefer_side(), lock_deg=lock)
        if choice is None and time.time() < self._reverse_stalled_until:
            # Reversing just stalled (a mat edge, a weak battery): a short
            # forward leg changes the angle so the next reverse can get out.
            choice = gentlest(table, self.p.avoid_wiggle_need_cm, self._prefer_side(),
                              lock_deg=lock)
        return choice, table

    def _step_avoid_planned(self, distance: float) -> bool:
        """Drive the gentlest clear path; back out only when there is none.
        False when the lidar cannot plan, so the sonar-only routine runs."""
        choice, table = self._forward_plan(distance)
        if table is None:
            return False
        if choice is not None:
            fraction, clear = choice
            straightish = abs(fraction) <= 0.3
            fast = (straightish and clear >= self.p.avoid_clear_cm
                    and distance >= self.p.avoid_clear_cm)
            if fraction:
                self._commit(fraction)
            self.detail = (f"clear ({min(clear, distance):.0f} cm)" if fraction == 0 else
                           f"steering {'left' if fraction > 0 else 'right'} "
                           f"{abs(fraction):.0%} ({clear:.0f} cm clear)")
            moved = self._creep(self.p.avoid_speed if fast else self.p.avoid_slow_speed, 0.25,
                                self.p.avoid_stop_cm if straightish else None, steer=fraction)
            if moved:
                self._stalled_backouts = 0
            if not moved and self.detail.startswith("blocked"):
                self._forward_blocked_until = time.time() + 1.0
            return True
        # Nothing clear ahead. If only the sonar says so, test it first.
        if self._probe("front", distance):
            return True
        # Back out on the lock that swings the nose toward the more open side.
        self.stop()
        left = max(c for f, c in table if f > 0)
        right = max(c for f, c in table if f < 0)
        side = self._prefer_side() or (1 if left >= right else -1)
        self._commit(side)
        self._back_out(side)
        return True

    def _back_out(self, side: int) -> None:
        """Reverse on the lock that swings the nose toward `side`. Behind is
        judged by sweeping the body along the reverse path (plus the rear
        sonar as a wall): a sofa beside the rear is not in the way, though a
        wedge behind the car used to count it and report "boxed in"."""
        options = (-side * 1.0, -side * 0.6, 0.0)
        if self._reverse_stalled_steer is not None and time.time() < self._reverse_stalled_until:
            # The last reverse stalled. Straight back first -- wheels on lock
            # scrub sideways and add most of the drag -- then the other side.
            stuck = self._reverse_stalled_steer
            options = (0.0,) + tuple(sorted((-side * 1.0, -side * 0.6, side * 0.6),
                                            key=lambda f: abs(f - stuck), reverse=True))

        def rear_table():
            rear = self.sonar_view("rear") if self.p.rear_sonar else None
            return self._path_table(False, options, sonar_cm=rear) or []

        steer = next((f for f, c in rear_table() if c >= self.p.avoid_reverse_need_cm), None)
        if steer is None and self._probe("rear", self.sonar_view("rear")):
            steer = next((f for f, c in rear_table() if c >= self.p.avoid_reverse_need_cm), None)
        if steer is None:
            room = ", ".join(f"{f:+.1f}: {c:.0f} cm" for f, c in rear_table())
            self.detail = f"boxed in -- nothing clear ahead, behind ({room})"
            time.sleep(1.0)
            return
        self.detail = f"backing out, swinging the nose {'left' if side > 0 else 'right'}"
        self.drive(-abs(self.p.avoid_reverse_speed), steer)
        started = time.time()
        nudged = False
        while time.time() - started < self.p.avoid_reverse_max_s and self.mode == "avoid":
            time.sleep(0.1)
            elapsed = time.time() - started
            if elapsed > 0.3 and self.stalled():
                if not nudged and self._nudge_forward():
                    nudged = True                    # run-up taken: reverse again
                    self.detail = "run-up taken, backing out again"
                    self.drive(-abs(self.p.avoid_reverse_speed), steer)
                    started = time.time()
                    continue
                self._reverse_stalled_until = time.time() + 4.0
                self._reverse_stalled_steer = steer
                self._stalled_backouts += 1
                if self._stalled_backouts >= 3:
                    self._give_up("can't go forward, and reversing stalls even after a run-up")
                    return
                break
            if elapsed > 0.3 and self.blocked_reason():
                break
            left_behind = dict(rear_table()).get(steer)
            if left_behind is not None and left_behind < self.p.avoid_reverse_need_cm / 2:
                break
            if elapsed >= self.p.avoid_reverse_min_s and self._forward_plan(self.sonar_view("front"))[0]:
                break
        self.stop()
        self.detail = f"backed out {time.time() - started:.1f} s, nose {'left' if side > 0 else 'right'}"

    def _probe(self, which: str, sonar_cm: float | None) -> bool:
        """The sonar alone is in the way and the lidar sees that path clear:
        nudge 3 cm toward it so the base node can tell a floor echo (which
        moves with the car) from a real object (which gets closer)."""
        if sonar_cm is None or sonar_cm > self.p.avoid_clear_cm:
            return False
        if time.time() - self._probed_at[which] < self.p.avoid_probe_every_s:
            return False
        forward = which == "front"
        setback = (self.p.avoid_front_sonar_setback_cm if forward
                   else self.p.avoid_rear_sonar_setback_cm)
        if sonar_cm - setback < 6.5:                # no room for a 3 cm nudge plus margin
            return False
        lidar = self._path_table(forward, (0.0,))
        if not lidar or lidar[0][1] < sonar_cm + 10.0:
            return False                            # the lidar sees something there too
        self._probed_at[which] = time.time()
        self.detail = f"checking the {which} sonar's {sonar_cm:.0f} cm -- 3 cm test nudge"
        self.drive(self.p.avoid_nudge_speed * (1 if forward else -1), 0.0, nudge_m=0.03)
        time.sleep(0.8)
        self.stop()
        time.sleep(0.2)
        return True

    def _nudge_forward(self) -> bool:
        """A few cm forward for a run-up. The base node measures it with the
        encoders and lets it through with only that much room (plus a margin
        and the brake slide), where an ordinary command would be refused.
        False if there is not even a centimetre to spare."""
        table = self._path_table(True, (0.0,))
        if not table:
            return False
        room = table[0][1]
        distance = self.sonar_view("front")
        if distance is not None:
            room = min(room, distance - self.p.avoid_front_sonar_setback_cm)
        nudge_cm = min(self.p.avoid_nudge_max_cm, room - 2.5)
        if nudge_cm < 1.0:
            return False
        self.detail = f"stuck behind -- {nudge_cm:.0f} cm run-up forward"
        self.drive(self.p.avoid_nudge_speed, 0.0, nudge_m=nudge_cm / 100.0)
        time.sleep(0.7)
        self.stop()
        time.sleep(0.15)
        return True

    def _give_up(self, why: str) -> None:
        """Truly stuck: stop rather than grind the motors and flatten the
        battery against something it cannot climb. A person has to help."""
        self.stop()
        self.start_mode("none")
        self.detail = f"stuck -- {why}. Need a hand."
        self.get_logger().warning(f"avoid gave up: {why}")
        self.buzzer_pub.publish(String(data="alert"))

    def _step_avoid_fallback(self, distance: float) -> None:
        """Sonar and lidar sectors only -- used when the lidar cannot plan."""
        if distance <= self.p.avoid_stop_cm:
            self.detail = f"backing up ({distance:.0f} cm)"
            self.stop()
            self._back_off(self.p.avoid_speed, 0.5)
            time.sleep(0.2)
        elif distance >= self.p.avoid_clear_cm:
            self.detail = f"clear ({distance:.0f} cm)"
            if self._creep(self.p.avoid_speed, 0.25, self.p.avoid_slow_cm):
                return
            self.detail = self.detail if self.detail.startswith(("stuck", "cliff", "blocked")) else "obstacle ahead"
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
