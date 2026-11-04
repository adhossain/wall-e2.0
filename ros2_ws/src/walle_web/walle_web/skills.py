"""
Robot skills for Claude mode: a few safe, high-level actions on the bridge.

Claude's tools (walle_mcp) call these through /api/command. Each one is
bounded -- distance, speed and time are capped here -- and moves only by
publishing ordinary DriveCommands, so the base node's cliff, collision,
lidar and stall guards judge every one of them exactly as they judge the
joystick. A refusal from the base ends a drive and is reported back, so
Claude learns WHY it stopped and can choose another way.

Only one drive or explore runs at a time. Any stop or manual drive from the
console or the IR remote cancels it.
"""

from __future__ import annotations

import base64
import collections
import math
import threading
import time

from nav_msgs.msg import Odometry
from rclpy.event_handler import SubscriptionEventCallbacks

from walle_hardware.guards import path_clearance_m
from walle_hardware.node_util import yaw_of
from walle_hardware.scan_geometry import robot_points, wrap180
from walle_interfaces.msg import DriveCommand, GimbalCommand

from . import config
from .audio import AudioUnavailable

from .audio import link as audio_link

# For subscriptions made and dropped while the executor runs. rclpy gives each
# subscription QoS event handlers by default, and the executor does not
# survive one being destroyed while it builds its wait set: InvalidHandle
# killed the bridge's ROS thread and the console lost every node.
NO_EVENTS = SubscriptionEventCallbacks(use_default_callbacks=False)

SECTORS = (("front", 0), ("front-left", 45), ("left", 90), ("back-left", 135),
           ("back", 180), ("back-right", -135), ("right", -90), ("front-right", -45))
STEER_CHOICES = (1.0, 0.6, 0.3, 0.0, -0.3, -0.6, -1.0)
LOOKAHEAD_M = 1.5
SENSORS_SETTLE_S = 2.5          # after waking: lidar, sonar and camera restart
MIN_PROGRESS_M = 0.01
STALL_S = 2.0
REFUSED_S = 0.4


class SkillsMixin:
    """Mixed into the Bridge node."""

    def _init_skills(self) -> None:
        self._job_lock = threading.Lock()
        self._job_cancel = threading.Event()
        self.job = ""                       # "drive" / "explore" while one runs

    def cancel_job(self) -> None:
        self._job_cancel.set()

    def _settle(self) -> None:
        """Give the sensors time to come back if the robot has just woken."""
        wait = SENSORS_SETTLE_S - (time.monotonic() - self.awake_since)
        if wait > 0:
            time.sleep(wait)

    # -- seeing ----------------------------------------------------------------
    def surroundings(self) -> dict:
        self._settle()
        out: dict = {"note": "lidar is about 20 cm up: low things (toys, mat edges, "
                             "cables) show only on the sonars"}
        asked = time.monotonic()
        self.scan_sub.touch()
        while self.scan_at < asked and time.monotonic() - asked < 2.0:
            time.sleep(0.05)                # the lidar stream may have been idle
        scan, at = self.scan, self.scan_at
        if scan is None or time.monotonic() - at > 1.0:
            out["lidar"] = "not available"
        else:
            points = robot_points(scan, self.laser_yaw.get(scan.header.frame_id, 0.0))
            nearest = {}
            for name, centre in SECTORS:
                ranges = [r for bearing, r in points if abs(wrap180(bearing - centre)) <= 22.5]
                nearest[name] = round(min(ranges) * 100) if ranges else None
            out["nearest_obstacle_cm"] = nearest
            geometry = self.node_status("base").get("geometry")
            if geometry:
                out["clear_path_cm"] = self._path_table(points, geometry)
                out["clear_path_note"] = (
                    f"how far the whole body can drive along each steering arc before "
                    f"touching something, capped at {LOOKAHEAD_M * 100:.0f}; steer +1 is full "
                    f"left, -1 full right")
        telemetry = self.telemetry()
        ranger = telemetry.get("ranger") or {}
        out["sonar_cm"] = {side: (ranger.get(side) or {}).get("distance")
                           for side in ("front", "rear")}
        cliff = telemetry.get("cliff") or {}
        out["cliff_ahead"] = bool(cliff.get("detected")) and bool(cliff.get("healthy"))
        return out

    def _path_table(self, points, geometry: dict) -> dict:
        right, left = geometry["lock_deg"]
        table = {}
        for direction, forward in (("forward", True), ("reverse", False)):
            row = {}
            for steer in STEER_CHOICES:
                angle = steer * (left if steer >= 0 else -right)
                travel = path_clearance_m(
                    points, forward, angle, geometry["wheelbase_m"], geometry["lidar_x_m"],
                    front_x_m=geometry["front_x_m"], rear_x_m=geometry["rear_x_m"],
                    half_width_m=geometry["half_width_m"], lookahead_m=LOOKAHEAD_M)
                row[f"steer {steer:+.1f}"] = round((LOOKAHEAD_M if travel is None else travel) * 100)
            table[direction] = row
        return table

    def look(self, pan_deg: float = 0.0, tilt_deg: float = 0.0) -> dict:
        """Point the camera: degrees from straight ahead, pan + left, tilt + up."""
        gimbal = self.node_status("gimbal")
        if not gimbal:
            return {"status": "error", "message": "gimbal node not running"}
        homes, channels = gimbal.get("servo_home", {}), gimbal.get("channels", {})
        home = {axis: float(homes.get(str(channels.get(axis)), 90.0)) for axis in ("pan", "tilt")}
        target = {"pan": home["pan"] + max(-90.0, min(90.0, float(pan_deg))),
                  "tilt": home["tilt"] + max(-50.0, min(50.0, float(tilt_deg)))}
        self.gimbal(GimbalCommand.MOVE, pan=target["pan"], tilt=target["tilt"])
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            servos = self.node_status("gimbal").get("servos", {})
            if all(abs(servos.get(a, 1e9) - target[a]) < 1.5 for a in target):
                break
            time.sleep(0.1)
        servos = self.node_status("gimbal").get("servos", {})
        return {"status": "ok",
                "pan_deg": round(servos.get("pan", target["pan"]) - home["pan"], 1),
                "tilt_deg": round(servos.get("tilt", target["tilt"]) - home["tilt"], 1)}

    def snapshot(self, timeout: float = 4.0) -> dict:
        """A JPEG captured after this call, base64, so the view is current."""
        self._settle()
        self.watch_video()
        with self.frame_condition:
            old = self.frame
            deadline = time.monotonic() + timeout
            # two new frames: the first may have been exposed mid-move
            for _ in range(2):
                while self.frame is old and time.monotonic() < deadline:
                    self.frame_condition.wait(timeout=0.5)
                old = self.frame
            frame = self.frame
        if frame is None:
            return {"status": "error", "message": "no camera frame"}
        return {"status": "ok", "jpeg_b64": base64.b64encode(frame).decode()}

    def speak(self, text: str, language: str = "en") -> dict:
        self.speaking_until = time.monotonic() + 30.0
        try:
            seconds = audio_link().speak(str(text)[:600], language)
        except AudioUnavailable as exc:
            self.speaking_until = 0.0
            return {"status": "error", "message": str(exc)}
        # most of it is still queued: deaf until it has been said, plus the room's echo
        self.speaking_until = time.monotonic() + min(seconds, 20.0) + 0.7
        time.sleep(min(seconds, 20.0))      # return when it has been said
        return {"status": "ok", "seconds": round(seconds, 1)}

    # -- moving ----------------------------------------------------------------
    def drive_distance(self, distance_cm: float, steer: float = 0.0, speed: float = 40.0) -> dict:
        """Drive a measured distance (negative = reverse) on a fixed steering."""
        limit = float(config.CLAUDE_MAX_DRIVE_CM)
        distance_cm = max(-limit, min(limit, float(distance_cm)))
        speed = max(20.0, min(float(config.CLAUDE_MAX_SPEED), abs(float(speed))))
        steer = max(-1.0, min(1.0, float(steer)))
        if abs(distance_cm) < 1.0:
            return {"status": "ok", "travelled_cm": 0, "stopped": "nothing to do"}
        if not self._job_lock.acquire(blocking=False):
            return {"status": "error", "message": f"busy with {self.job}"}
        try:
            self.job = "drive"
            self._job_cancel.clear()
            self.stop_autonomy()
            self.drive_state = {"direction": "stop", "steer": 0.0}
            self.manual_active = False
            self._settle()
            return self._drive_loop(distance_cm, steer, speed)
        finally:
            self.job = ""
            self._job_lock.release()

    def _drive_loop(self, distance_cm: float, steer: float, speed: float) -> dict:
        poses: collections.deque = collections.deque()
        sub = self.create_subscription(Odometry, "/odom", lambda m: poses.append(m.pose.pose), 10,
                                       event_callbacks=NO_EVENTS)
        sign = 1.0 if distance_cm > 0 else -1.0
        target = abs(distance_cm) / 100.0
        start = time.monotonic()
        deadline = start + target / 0.08 + 3.0           # slower than 8 cm/s: something is wrong
        travelled, last, first_yaw, yaw = 0.0, None, None, None
        mark, mark_at, refused_at = 0.0, start, None
        reason = "reached the distance"
        try:
            while True:
                now = time.monotonic()
                while poses:
                    pose = poses.popleft()
                    xy = (pose.position.x, pose.position.y)
                    if last is not None:
                        travelled += math.hypot(xy[0] - last[0], xy[1] - last[1])
                    last, yaw = xy, yaw_of(pose.orientation)
                    first_yaw = yaw if first_yaw is None else first_yaw
                if travelled >= target - 0.005:
                    break
                if self._job_cancel.is_set():
                    reason = "cancelled by a person"
                    break
                refused = self.node_status("base").get("motors", {}).get("refused", "")
                if refused:
                    refused_at = refused_at or now
                    if now - refused_at > REFUSED_S:
                        reason = f"blocked by the safety guard: {refused}"
                        break
                else:
                    refused_at = None
                if travelled - mark > MIN_PROGRESS_M:
                    mark, mark_at = travelled, now
                elif now - mark_at > STALL_S:
                    reason = "not moving: stuck or wheels slipping"
                    break
                if now > deadline:
                    reason = "too slow, gave up"
                    break
                self._publish_drive(sign * speed, steer)
                time.sleep(0.05)
        finally:
            for _ in range(3):
                self._publish_drive(0.0, 0.0)
                time.sleep(0.05)
            self.destroy_subscription(sub)
        turned = 0.0 if first_yaw is None else wrap180(math.degrees(yaw - first_yaw))
        return {"status": "ok", "travelled_cm": round(sign * travelled * 100),
                "heading_change_deg": round(turned), "stopped": reason}

    def _publish_drive(self, speed: float, steer: float) -> None:
        msg = DriveCommand(speed=float(speed), steer=float(steer), source="claude")
        msg.header.stamp = self.get_clock().now().to_msg()
        self.drive_pub.publish(msg)

    def explore(self, seconds: float = 20.0) -> dict:
        """Wander with the robot's own obstacle avoidance for a while."""
        seconds = max(3.0, min(float(config.CLAUDE_MAX_EXPLORE_S), float(seconds)))
        if not self._job_lock.acquire(blocking=False):
            return {"status": "error", "message": f"busy with {self.job}"}
        try:
            self.job = "explore"
            self._job_cancel.clear()
            self._settle()
            before = self.node_status("base").get("odometry", {})
            self.vision("mode none")
            self.behaviour("avoid")
            cancelled = self._job_cancel.wait(seconds)
            detail = self.node_status("behaviours").get("detail", "")
            self.behaviour("none")
            after = self.node_status("base").get("odometry", {})
        finally:
            self.job = ""
            self._job_lock.release()
        moved = (after.get("distance_m", 0.0) or 0.0) - (before.get("distance_m", 0.0) or 0.0)
        turned = wrap180((after.get("heading_deg") or 0.0) - (before.get("heading_deg") or 0.0))
        return {"status": "ok", "travelled_cm": round(moved * 100), "heading_change_deg": round(turned),
                "stopped": "cancelled by a person" if cancelled else f"{seconds:.0f} s up",
                "last_avoidance_note": detail}

    def halt(self) -> dict:
        """Claude's own stop: motion and modes, not the conversation."""
        self.cancel_job()
        self.stop_autonomy()
        self.drive_state = {"direction": "stop", "steer": 0.0}
        self.apply_drive()
        return {"status": "ok"}
