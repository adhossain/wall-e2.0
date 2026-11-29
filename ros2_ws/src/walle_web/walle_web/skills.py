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
from std_msgs.msg import String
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
SENSORS_SETTLE_S = 2.5          # after waking: lidar, ToFs and camera restart
MIN_PROGRESS_M = 0.01
STALL_S = 2.0
REFUSED_S = 0.4

# HuskyLens: 320x240 picture, about 5 px per degree (~64 deg across).
HUSKY_W, HUSKY_H = 320, 240
HUSKY_PX_PER_DEG = 5.0
RADAR_MATCH_DEG = 12.0      # a HuskyLens face within this of a radar target is that person
RADAR_STALE_S = 2.0
HUSKY_MODES = ("face", "tracking", "objects", "line", "colour", "tag", "classify")
HUSKY_CENTRE_PX = 60            # this close to the middle counts as "in the middle"
LED_MODES = ("off", "solid", "breathe", "flowing", "police", "rainbow")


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
                             "cables) show only on the front/rear ToF sensors"}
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
        out["tof_cm"] = {side: (ranger.get(side) or {}).get("distance")
                         for side in ("front", "rear")}
        cliff = telemetry.get("cliff") or {}
        out["cliff_ahead"] = bool(cliff.get("detected")) and bool(cliff.get("healthy"))
        radar = self._radar_people()
        if radar is not None:
            out["people_radar"] = radar
        return out

    # -- people: HLK-LD2450 radar (where) + HuskyLens camera (who) ---------------------
    def _radar_people(self) -> list[dict] | None:
        """People the radar sees now, nearest first, robot frame (bearing + left), or None
        when the radar is not reporting. It sees moving people best, out to ~6 m, in a
        cone about 60 deg either side of straight ahead."""
        radar = self.node_status("esp32").get("radar") or {}
        age = radar.get("age_s")
        if age is None or age > RADAR_STALE_S:
            return None
        people = [{"distance_m": t["distance_m"], "bearing_deg": round(t["bearing_deg"]),
                   "moving": abs(t.get("speed_mps") or 0.0) > 0.05}
                  for t in radar.get("targets") or []]
        return sorted(people, key=lambda p: p["distance_m"])

    def find_people(self, identify: bool = True) -> dict:
        """Radar finds where people are; with identify, the camera head turns to each
        one (within its +-90 deg pan) and the HuskyLens says who it is."""
        self._settle()
        people = self._radar_people()
        if people is None:
            return {"status": "error", "message": "radar not reporting (LD2450 on the ESP32)"}
        if not people:
            return {"status": "ok", "people": [], "note": "the radar sees nobody (it can miss "
                    "people who stay completely still; who_is_there checks the camera view)"}
        if identify:
            start_pan, start_tilt = self._head_angles()
            for person in people[:3]:
                if abs(person["bearing_deg"]) > 90:
                    person["who"] = "behind the head's reach -- turn the robot to see"
                    continue
                self.look(person["bearing_deg"], 10.0)
                time.sleep(0.8)                         # HuskyLens needs a few frames
                view = self._husky_now(wait_s=1.0)
                blocks = [o for o in view.get("objects") or [] if o.get("kind") == "block"]
                if not blocks:
                    person["who"] = "nobody recognisable in the camera view"
                    continue
                best = min(blocks, key=lambda o: abs(o["x"] - HUSKY_W / 2))
                person["who"] = self._husky_label(best)
            self.look(start_pan, start_tilt)
        return {"status": "ok", "people": people,
                "note": "bearing from the robot's nose, + left. 'who' comes from the HuskyLens "
                        "in its current mode (face mode names learned faces)."}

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
    def _guards_off(self) -> dict | None:
        """The console's "disable all movement guards" is for a person driving
        by hand through a tight spot. Claude never drives without them."""
        if self.node_status("base").get("guards_off"):
            return {"status": "error", "message": (
                "movement guards are switched off in the console, so I won't drive on my "
                "own. Ask the person to switch them back on.")}
        return None

    def follow(self, action: str = "start", x: float = 0.5, y: float = 0.5) -> dict:
        """Follow a person on the robot's own loop (vision followDrive, ~12
        frames a second): the camera stays on them and the car drives to hold
        the distance they were at when picked. Claude only starts, checks and
        stops it -- one drive/look round trip per step took seconds and made
        following stop-and-go. x, y: where the person is in the camera
        picture (0..1, from the left/top), e.g. read off a snapshot."""
        action = str(action or "start").strip().lower()
        if action in ("stop", "off"):
            self.vision("mode none")
            self.drive_pub.publish(DriveCommand(speed=0.0, steer=0.0, source="claude"))
            return {"status": "ok", "following": False}
        if action == "status":
            return {"status": "ok", "following": self.mode() == "followDrive",
                    **self._follow_info()}
        blocked = self._guards_off()
        if blocked:
            return blocked
        x, y = max(0.0, min(1.0, float(x))), max(0.0, min(1.0, float(y)))
        self.husky_track_pub.publish(String(data="off"))   # the follower aims the head itself
        self.behaviour("none")
        self.vision("mode followDrive")
        self.vision("drive on")
        time.sleep(0.5)                                     # let the mode switch land
        self.vision(f"select {x} {y}")
        deadline = time.monotonic() + 4.0
        info = {}
        while time.monotonic() < deadline:
            time.sleep(0.3)
            info = self._follow_info()
            if info.get("locked"):
                return {"status": "ok", "following": True, **info,
                        "note": "the robot now follows on its own; you can talk meanwhile. "
                                "follow(action='status') to check, follow(action='stop') to end."}
        self.vision("mode none")
        return {"status": "error", "following": False, **info,
                "message": "could not lock on anything at that spot -- take a snapshot and "
                           "give the person's position (x, y from the top-left, 0..1)"}

    def _follow_info(self) -> dict:
        info = self.node_status("vision").get("camera", {}).get("follow") or {}
        keep = ("kind", "locked", "note", "distance_m", "hold_m", "speed", "bearing")
        return {k: info.get(k) for k in keep if k in info}

    def drive_distance(self, distance_cm: float, steer: float = 0.0, speed: float = 40.0) -> dict:
        """Drive a measured distance (negative = reverse) on a fixed steering."""
        limit = float(config.CLAUDE_MAX_DRIVE_CM)
        distance_cm = max(-limit, min(limit, float(distance_cm)))
        speed = max(20.0, min(float(config.CLAUDE_MAX_SPEED), abs(float(speed))))
        steer = max(-1.0, min(1.0, float(steer)))
        if abs(distance_cm) < 1.0:
            return {"status": "ok", "travelled_cm": 0, "stopped": "nothing to do"}
        if self._guards_off():
            return self._guards_off()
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
        if self._guards_off():
            return self._guards_off()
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

    # -- HuskyLens (AI camera on the head, with the head ToF under its lens) ------
    def _head_angles(self) -> tuple[float, float]:
        """Where the head points, degrees from straight ahead (pan + left, tilt + up)."""
        gimbal = self.node_status("gimbal")
        homes, channels = gimbal.get("servo_home", {}), gimbal.get("channels", {})
        servos = gimbal.get("servos", {})
        out = []
        for axis in ("pan", "tilt"):
            home = float(homes.get(str(channels.get(axis)), 90.0))
            out.append(float(servos.get(axis, home)) - home)
        return out[0], out[1]

    def _husky_now(self, wait_s: float = 2.0) -> dict:
        self._settle()
        deadline = time.monotonic() + wait_s
        view = self.husky_view()
        while not view.get("available") and time.monotonic() < deadline:
            time.sleep(0.1)
            view = self.husky_view()
        return view

    @staticmethod
    def _husky_label(obj: dict) -> str:
        if obj.get("name"):
            return obj["name"]
        return f"learned #{obj['id']} (no name)" if obj.get("id") else "not learned"

    def who_is_there(self) -> dict:
        """What the HuskyLens sees now, with learned names and directions."""
        view = self._husky_now()
        if not view.get("available"):
            return {"status": "error", "message": f"HuskyLens: {view.get('error') or 'no results'}"}
        head_pan, head_tilt = self._head_angles()
        seen = []
        for obj in view.get("objects") or []:
            if obj.get("kind") != "block":
                seen.append({"kind": "line arrow", "from": [obj.get("x"), obj.get("y")],
                             "to": [obj.get("w"), obj.get("h")]})
                continue
            dx, dy = HUSKY_W / 2 - obj["x"], HUSKY_H / 2 - obj["y"]
            seen.append({
                "who": self._husky_label(obj), "id": obj.get("id"),
                "in_picture": ("middle" if abs(dx) <= HUSKY_CENTRE_PX else
                               "left" if dx > 0 else "right"),
                "bearing_deg": round(head_pan + dx / HUSKY_PX_PER_DEG),
                "elevation_deg": round(head_tilt + dy / HUSKY_PX_PER_DEG),
                "size_pct_of_picture": round(100.0 * obj["w"] * obj["h"] / (HUSKY_W * HUSKY_H), 1),
            })
        track = view.get("track") or {}
        radar = self._radar_people()
        if radar is not None:
            for person in radar:        # put names to radar targets the camera also sees
                match = [s for s in seen if "who" in s
                         and abs(s["bearing_deg"] - person["bearing_deg"]) <= RADAR_MATCH_DEG]
                if match:
                    person["who"] = match[0]["who"]
        return {
            "status": "ok", "mode": view.get("mode"), "mode_ready": bool(view.get("applied")),
            "radar_people": radar if radar is not None else "radar not reporting",
            "seen": seen, "known_names": view.get("names") or {},
            "learned_count": view.get("learned", 0),
            "head_pan_tilt_deg": [round(head_pan), round(head_tilt)],
            "head_distance_cm": view.get("head_cm"),
            "tracking": {"target": track.get("target"), "name": track.get("name") or "",
                         "state": track.get("state", "off"),
                         "distance_cm": track.get("distance_cm"),
                         "distance_source": track.get("distance_source")},
            "note": ("bearing is from the robot's nose, + left. head_distance_cm is the head "
                     "ToF: the distance to whatever is in the MIDDLE of the picture. While you "
                     "track someone, tracking.distance_cm is THEIR distance (head ToF close up, "
                     "the human radar further away or off-centre) -- use that one."),
        }

    def husky_mode(self, mode: str) -> dict:
        mode = str(mode).lower().strip()
        if mode not in HUSKY_MODES:
            return {"status": "error", "message": f"mode must be one of {', '.join(HUSKY_MODES)}"}
        self.husky_pub.publish(String(data=f"mode {mode}"))
        deadline = time.monotonic() + 4.0
        while time.monotonic() < deadline:
            view = self.husky_view()
            if view.get("mode") == mode and view.get("applied"):
                return {"status": "ok", "mode": mode, "known_names": view.get("names") or {}}
            time.sleep(0.2)
        return {"status": "ok", "mode": mode, "note": "sent, but the HuskyLens has not confirmed yet"}

    def learn(self, name: str) -> dict:
        """Teach the HuskyLens whatever is in the middle of its picture, by name."""
        name = " ".join(str(name).split())[:20]
        if not name:
            return {"status": "error", "message": "give a name"}
        view = self._husky_now()
        if not view.get("available"):
            return {"status": "error", "message": f"HuskyLens: {view.get('error') or 'no results'}"}
        blocks = [o for o in view.get("objects") or [] if o.get("kind") == "block"]
        centred = [o for o in blocks if abs(o["x"] - HUSKY_W / 2) <= HUSKY_CENTRE_PX
                   and abs(o["y"] - HUSKY_H / 2) <= HUSKY_CENTRE_PX]
        if not centred:
            return {"status": "error", "message": (
                f"nothing in the middle of the HuskyLens picture ({len(blocks)} seen elsewhere). "
                f"Point the head at them (look or track) and try again. Mode is {view.get('mode')}.")}
        target = min(centred, key=lambda o: math.hypot(o["x"] - HUSKY_W / 2, o["y"] - HUSKY_H / 2))
        if target.get("id"):
            old = target.get("name") or ""
            self.husky_pub.publish(String(data=f"name {target['id']} {name}"))
            return {"status": "ok", "id": target["id"],
                    "message": (f"already learned as #{target['id']}"
                                + (f" ({old})" if old else "") + f"; now named {name}")}
        used = {int(k) for k in (view.get("names") or {}) if str(k).isdigit()}
        ident = max([int(view.get("learned") or 0), *used, 0]) + 1
        self.husky_pub.publish(String(data=f"learn {ident} {name}"))
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            time.sleep(0.3)
            if any(o.get("id") == ident for o in self.husky_view().get("objects") or []):
                return {"status": "ok", "id": ident, "message": f"learned {name} as #{ident}"}
        return {"status": "ok", "id": ident,
                "message": f"asked to learn {name} as #{ident}; not seen back yet -- check with who_is_there"}

    def track(self, target: str) -> dict:
        """Keep a HuskyLens target centred with the head: a name, an id, 'middle', or 'off'."""
        target = str(target).strip()
        if target.lower() in ("off", "stop", "none", ""):
            self.husky_track_pub.publish(String(data="off"))
            return {"status": "ok", "tracking": "off"}
        view = self._husky_now()
        names = view.get("names") or {}
        if target.lower() in ("middle", "centre", "center", "nearest"):
            blocks = [o for o in view.get("objects") or [] if o.get("kind") == "block"]
            if not blocks:
                return {"status": "error", "message": "the HuskyLens sees nothing to track"}
            pick = min(blocks, key=lambda o: math.hypot(o["x"] - HUSKY_W / 2, o["y"] - HUSKY_H / 2))
            command = f"id {pick['id']}" if pick.get("id") else f"near {pick['x']} {pick['y']}"
            label = self._husky_label(pick)
        elif target.isdigit():
            command, label = f"id {int(target)}", names.get(target, f"#{target}")
        else:
            ident = next((k for k, v in names.items() if v.lower() == target.lower()), None)
            if ident is None:
                return {"status": "error", "message": (
                    f"no one called {target!r} is learned in {view.get('mode')} mode; "
                    f"known: {names or 'nobody'}")}
            command, label = f"id {ident}", names[ident]
        self.husky_track_pub.publish(String(data=command))
        time.sleep(2.0)                     # give the head a moment to centre
        status = self.node_status("husky_track")
        return {"status": "ok", "tracking": label, "state": status.get("state"),
                "distance_cm": status.get("distance_cm"),
                "distance_source": status.get("distance_source"),
                "bearing_deg": status.get("bearing_deg"),
                "note": "distance_cm is their distance: the head ToF while they are centred "
                        "and close, else the human radar matched to them. State 'radar' means "
                        "the face is out of view and the head is following them by radar; "
                        "'lost' means neither camera nor radar has them."}

    def lights(self, mode: str, r: float = 0, g: float = 0, b: float = 0) -> dict:
        mode = str(mode).lower().strip()
        if mode not in LED_MODES:
            return {"status": "error", "message": f"mode must be one of {', '.join(LED_MODES)}"}
        rgb = [max(0, min(255, int(v or 0))) for v in (r, g, b)]
        if mode in ("solid", "breathe", "flowing") and any(rgb):
            self.leds(f"{mode} {rgb[0]} {rgb[1]} {rgb[2]}")
        else:
            self.leds(mode)
        return {"status": "ok", "lights": mode}

    def sleep_after_turn(self) -> dict:
        """Claude asks to sleep: do it once its current turn has finished
        (sleeping now would stop Claude mid-answer)."""
        def later() -> None:
            deadline = time.monotonic() + 90.0
            time.sleep(1.0)
            while self.claude.busy and time.monotonic() < deadline:
                time.sleep(0.5)
            self.sleep("Claude")
        threading.Thread(target=later, daemon=True).start()
        return {"status": "ok", "message": "going to sleep when this answer is finished"}

    def halt(self) -> dict:
        """Claude's own stop: motion and modes, not the conversation."""
        self.cancel_job()
        self.stop_autonomy()
        self.drive_state = {"direction": "stop", "steer": 0.0}
        self.apply_drive()
        return {"status": "ok"}
