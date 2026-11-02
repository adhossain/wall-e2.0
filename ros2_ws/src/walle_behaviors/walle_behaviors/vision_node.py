"""
Camera modes and the video stream the web console shows.

Frames come from camera_ros (/camera/image_raw, libcamera underneath); this
node runs the active OpenCV mode on each one, draws its overlay, and
publishes the result as JPEG on /vision/image/compressed. The web bridge
broadcasts that one stream to every browser, so five viewers cost the same
as one.

Modes (the original protocol's names, so old clients keep working):
    none         pass-through
    findColor    follow a coloured blob with the gimbal
    watchDog     motion detection; events on /vision/motion
    findlineCV   follow a line on the floor, driving the car
    trackObject  CamShift on a hue histogram of a picked region
    followDrive  tap a person, face or object; the car follows it (follow.py)

Control on /vision/command (std_msgs/String):
    mode <name> | color H S V | select X Y | centre | clear
    follow on|off | drive on|off | line_color 0|255 | line_row_1 N
    line_row_2 N | threshold N | night on|off|auto|manual

Line following drives through /cmd_drive like everything else, so the base
node's guards apply. This car cannot spin: when the line is lost the old
"spin back toward it" became a stop.

Night vision (IR illuminator on a GPIO, OFF in config) uses the image
itself as the light meter, with separate on/off thresholds, a dwell time
and a minimum hold so that switching the lamp on -- which brightens the
very scene being measured -- cannot make it oscillate.
"""

from __future__ import annotations

import bisect
import dataclasses
import datetime
import json
import math
import threading
import time

import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image, JointState, LaserScan
from std_msgs.msg import String

from walle_hardware.drivers import gpio
from rclpy.qos import QoSProfile, ReliabilityPolicy

from walle_hardware.node_util import (LATCHED, OK, SENSOR, WARN, StatusPublisher, declare, run,
                                     watch_static_yaw)
from walle_hardware.scan_geometry import nearest_in_sector, robot_points
from walle_interfaces.msg import DriveCommand, GimbalCommand

from .filters import PID, Kalman1D
from .follow import FollowParams, follow_command

try:
    import cv2
    from cv_bridge import CvBridge
    IMPORT_ERROR = ""
except ImportError as exc:  # pragma: no cover
    cv2 = None
    CvBridge = None
    IMPORT_ERROR = str(exc)

FONT = 0  # cv2.FONT_HERSHEY_SIMPLEX
LATEST = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
MODES = ("none", "findColor", "watchDog", "findlineCV", "trackObject", "followDrive")

DEFAULTS = {
    "image_topic": "/camera/image_raw",
    # Decode camera_ros's JPEG rather than take raw frames: a 900 KB raw
    # frame crossing processes arrived at ~5 fps under load, the 30 KB JPEG
    # at the camera's full rate, and imdecode costs a few ms.
    "use_compressed": True,
    "jpeg_topic": "/camera/image_raw/compressed",
    "jpeg_quality": 70,
    "fps_limit": 24.0,
    "stale_s": 2.0,
    "color_lower": [24, 100, 100],         # yellow-ish, OpenCV HSV
    "color_upper": [44, 255, 255],
    "motion_min_area": 5000,
    "line.threshold": 80,
    "line.row_1": 440,
    "line.row_2": 380,
    "line.color": 255,                     # 255 = white line, 0 = black
    "line.turn_speed": 45.0,
    "line.forward_speed": 45.0,
    "line.turn_fraction": 0.6,
    "line.tilt_deg": 60.0,
    "track.select_fraction": 0.22,
    "track.min_confidence": 24.0,
    "track.lost_frames": 12,
    "track.deadzone_px": 26,
    "track.reacquire_min": 90.0,
    "night.enabled": False,
    "night.pin": 25,
    "night.active_high": True,
    "night.auto": True,
    "night.on_luma": 45.0,
    "night.off_luma": 110.0,
    "night.dwell_s": 4.0,
    "night.min_hold_s": 20.0,
    "follow.scan_stale_s": 0.5,
    "follow.half_res": True,               # decode at 320x240: ~3x cheaper per frame
    "follow.lidar_half_deg": 4.0,
    **{f"follow.{f.name}": f.default for f in dataclasses.fields(FollowParams)},
}


class VisionNode(Node):
    def __init__(self) -> None:
        super().__init__("vision")
        self.p = declare(self, DEFAULTS)
        self.bridge = CvBridge() if CvBridge else None
        self.mode = "none"
        self.fps = 0.0
        self.luma = None
        self.cv_error = ""
        self.frames = 0
        self._last_frame = 0.0
        self._last_publish = 0.0
        self._lock = threading.RLock()

        # findColor
        self.color_lower = np.array(self.p.color_lower, dtype=np.uint8)
        self.color_upper = np.array(self.p.color_upper, dtype=np.uint8)
        self.color_found = False
        self._pan_pid = PID(kp=0.045, kd=0.006, output_limit=6.0)
        self._tilt_pid = PID(kp=0.040, kd=0.005, output_limit=6.0)
        self._kalman_x = Kalman1D()
        self._kalman_y = Kalman1D()
        self._box = None
        # trackObject
        self._track_window = None
        self._track_hist = None
        self._track_pending = None
        self.track_locked = False
        self._track_lost = 0
        self._track_pan = PID(kp=0.040, kd=0.006, output_limit=5.0)
        self._track_tilt = PID(kp=0.035, kd=0.005, output_limit=5.0)
        self.track_follow = True
        # watchDog
        self._average = None
        self._motion_box = None
        self._last_motion = 0.0
        # findlineCV
        self.line_threshold = int(self.p.line_threshold)
        self.line_row_1 = int(self.p.line_row_1)
        self.line_row_2 = int(self.p.line_row_2)
        self.line_color = int(self.p.line_color)
        self.cv_drive = True
        self._line_center = None
        # followDrive
        self.fp = FollowParams(**{f.name: getattr(self.p, f"follow_{f.name}")
                                  for f in dataclasses.fields(FollowParams)})
        self.follower = None
        self._follow_subs = []
        self._follow_speed = 0.0
        self._follow_steer = 0.0
        self._follow_t = time.monotonic()
        self._follow_info: dict = {}
        self._follow_lidar: float | None = None   # last accepted lidar distance to the target
        self._follow_lidar_misses = 0
        self._scan = None
        self._joints: list[tuple[float, float, float]] = []   # (stamp s, pan, tilt) joint deg
        self._home_pan_deg = 0.0
        self._directions = {"pan": -1, "tilt": -1}
        self._frame_stamp = 0.0
        self._laser_yaw: dict[str, float] = {}
        # night vision
        self.night_auto = bool(self.p.night_auto)
        self.night_on = False
        self.night_reason = "disabled in config"
        self.night_error = "disabled in config"
        self._night_changed = 0.0
        self._night_candidate = None
        self._night_since = None
        self._lamp = None
        if self.p.night_enabled:
            self._open_lamp()

        self.jpeg_pub = self.create_publisher(CompressedImage, "/vision/image/compressed", SENSOR)
        self.motion_pub = self.create_publisher(String, "/vision/motion", 10)
        self.drive_pub = self.create_publisher(DriveCommand, "/cmd_drive", 10)
        self.gimbal_pub = self.create_publisher(GimbalCommand, "/gimbal/cmd", 10)
        self.status = StatusPublisher(self, "camera / OpenCV")
        # Raw frames only while something needs them. Decoding 900 KB frames
        # in Python costs most of a core; with no mode active the console
        # streams camera_ros's own JPEG (/camera/image_raw/compressed) instead.
        # Depth 1: always the newest frame, never a queue of stale ones.
        self.raw_sub = None
        self._update_subscription()
        # While no mode runs this node takes no frames at all; the web bridge
        # measures the camera's JPEG stream it is already relaying.
        self.create_subscription(String, "/vision/command", self._on_command, 10)
        self.create_subscription(String, "/gimbal/status", self._on_gimbal_status, LATCHED)
        watch_static_yaw(self, "base_link",
                         lambda frame, yaw: self._laser_yaw.__setitem__(frame, yaw))
        self.create_timer(0.5, self._publish_status)
        self.create_timer(0.5, self._night_tick)
        if cv2 is None:
            self.get_logger().error(f"OpenCV/cv_bridge missing: {IMPORT_ERROR}")

    # -- commands ------------------------------------------------------------
    def _on_command(self, msg: String) -> None:
        parts = msg.data.split()
        if not parts:
            return
        word, args = parts[0], parts[1:]
        try:
            if word == "mode" and args:
                self.set_mode(args[0])
            elif word == "color" and len(args) >= 3:
                h, s, v = (int(float(a)) for a in args[:3])
                with self._lock:
                    self.color_lower = np.array([max(0, h - 15), max(0, s - 90), max(0, v - 90)],
                                                dtype=np.uint8)
                    self.color_upper = np.array([min(179, h + 15), min(255, s + 90),
                                                 min(255, v + 90)], dtype=np.uint8)
            elif word == "select" and len(args) >= 2:
                self.select_target(float(args[0]), float(args[1]))
            elif word == "centre":
                self.select_target(0.5, 0.5)
            elif word == "clear":
                with self._lock:
                    self._track_window = self._track_hist = self._track_pending = None
                    self.track_locked = False
                    if self.follower is not None:
                        self.follower.clear()
                if self.mode == "followDrive":
                    self._drive(0.0, 0.0, "follow")
            elif word == "follow" and args:
                self.track_follow = args[0] == "on"
            elif word == "drive" and args:
                self.cv_drive = args[0] == "on"
                if not self.cv_drive:
                    self._drive(0.0, 0.0)
            elif word == "line_color" and args:
                self.line_color = 255 if int(float(args[0])) else 0
            elif word in ("line_row_1", "line_row_2", "threshold") and args:
                value = int(float(args[0]))
                setattr(self, "line_threshold" if word == "threshold" else word, value)
            elif word == "night" and args:
                self.night_command(args[0])
            else:
                self.get_logger().warning(f"unknown vision command: {msg.data}")
        except ValueError:
            self.get_logger().warning(f"bad vision command: {msg.data}")

    def _update_subscription(self) -> None:
        needed = self.mode != "none" or self._lamp is not None   # night auto meters luma
        if needed and self.raw_sub is None and self.p.use_compressed:
            self.raw_sub = self.create_subscription(CompressedImage, self.p.jpeg_topic,
                                                    self._on_image, LATEST)
        elif needed and self.raw_sub is None:
            self.raw_sub = self.create_subscription(Image, self.p.image_topic,
                                                    self._on_image, LATEST)
        elif not needed and self.raw_sub is not None:
            self.destroy_subscription(self.raw_sub)
            self.raw_sub = None
            self._last_publish = 0.0

    def set_mode(self, mode: str) -> None:
        if mode not in MODES:
            self.get_logger().warning(f"unknown camera mode: {mode}")
            return
        with self._lock:
            if mode == self.mode:
                return
            leaving_line = self.mode in ("findlineCV", "followDrive")
            self.mode = mode
            self._average = self._box = self._motion_box = self._line_center = None
            self._track_pending = None
            self.track_locked = False
            self._pan_pid.reset()
            self._tilt_pid.reset()
        if leaving_line or mode == "none":
            self._drive(0.0, 0.0)
        self._set_follow(mode == "followDrive")
        self._update_subscription()
        if mode == "findlineCV":
            self.gimbal_pub.publish(GimbalCommand(mode=GimbalCommand.MOVE, pan=math.nan,
                                                  tilt=float(self.p.line_tilt_deg)))
        self.get_logger().info(f"camera mode: {mode}")

    def select_target(self, nx: float, ny: float) -> None:
        """Normalised 0-1 coordinates, so the browser needs no resolution."""
        if self.mode == "followDrive" and self.follower is not None:
            self.follower.select(nx, ny)
            self._track_pan.reset()
            self._track_tilt.reset()
            return
        with self._lock:
            self._track_pending = (max(0.0, min(1.0, nx)), max(0.0, min(1.0, ny)))
            self.track_locked = False
            self._track_lost = 0
            self._track_pan.reset()
            self._track_tilt.reset()

    def _drive(self, speed: float, steer: float, source: str = "line") -> None:
        self.drive_pub.publish(DriveCommand(speed=float(speed), steer=float(steer), source=source))

    def _gimbal(self, pan: float, tilt: float, speed: float) -> None:
        self.gimbal_pub.publish(GimbalCommand(mode=GimbalCommand.RELATIVE, pan=float(pan),
                                              tilt=float(tilt), speed=float(speed)))

    # -- frames --------------------------------------------------------------
    def _on_image(self, msg) -> None:
        if self.bridge is None:
            return
        now = time.monotonic()
        # Rate-limit the whole pipeline: the camera may run faster than the
        # browser needs, and every frame costs a JPEG encode.
        if now - self._last_publish < 1.0 / max(1.0, self.p.fps_limit):
            return
        try:
            if isinstance(msg, CompressedImage):
                flag = (cv2.IMREAD_REDUCED_COLOR_2
                        if self.mode == "followDrive" and self.p.follow_half_res
                        else cv2.IMREAD_COLOR)
                frame = cv2.imdecode(np.frombuffer(msg.data, np.uint8), flag)
                if frame is None:
                    raise ValueError("undecodable JPEG")
            else:
                frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as exc:
            self.cv_error = f"cannot convert {msg.encoding} frames: {exc}"
            return
        self.frames += 1
        self._frame_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.frames % 8 == 0:
            # Cheap light meter on a subsampled frame; drives night vision.
            self.luma = float(frame[::8, ::8].mean())
        try:
            frame = self._process(frame)
        except Exception as exc:
            # Not debug: a silent failure here looks exactly like "the
            # feature does nothing", which is impossible to diagnose.
            self.get_logger().warning(f"CV step failed in mode {self.mode}: {exc}",
                                      throttle_duration_sec=5.0)
            self.cv_error = str(exc)
        ok, buffer = cv2.imencode(".jpg", frame, [int(cv2.IMWRITE_JPEG_QUALITY),
                                                  int(self.p.jpeg_quality)])
        if ok:
            out = CompressedImage(format="jpeg", data=buffer.tobytes())
            out.header = msg.header
            self.jpeg_pub.publish(out)
        self.fps = round(1.0 / max(1e-3, now - self._last_publish), 1) if self._last_publish else 0.0
        self._last_publish = now
        self._last_frame = now

    def _process(self, frame):
        mode = self.mode
        if mode == "findColor":
            self._find_color(frame)
            return self._draw_color(frame)
        if mode == "watchDog":
            self._watch_dog(frame)
            return self._draw_motion(frame)
        if mode == "findlineCV":
            return self._find_line(frame)
        if mode == "trackObject":
            return self._track_object(frame)
        if mode == "followDrive":
            return self._follow_drive(frame)
        return frame

    # findColor ---------------------------------------------------------------
    def _find_color(self, frame) -> None:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.color_lower, self.color_upper)
        mask = cv2.dilate(cv2.erode(mask, None, iterations=2), None, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            self.color_found, self._box = False, None
            return
        (x, y), radius = cv2.minEnclosingCircle(max(contours, key=cv2.contourArea))
        if radius < 8:
            self.color_found, self._box = False, None
            return
        self.color_found = True
        self._box = (x, y, radius)
        height, width = frame.shape[:2]
        error_x = width / 2 - self._kalman_x.update(x)
        error_y = height / 2 - self._kalman_y.update(y)
        pan = self._pan_pid.update(error_x) * 0.1 if abs(error_x) > 18 else 0.0
        tilt = self._tilt_pid.update(error_y) * 0.1 if abs(error_y) > 18 else 0.0   # + = look up
        if pan or tilt:
            self._gimbal(pan, tilt, 90.0)

    def _draw_color(self, frame):
        label = "target locked" if self.color_found else "searching"
        cv2.putText(frame, label, (12, 26), FONT, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        if self._box:
            x, y, radius = self._box
            cv2.circle(frame, (int(x), int(y)), int(radius), (0, 255, 128), 2)
            cv2.circle(frame, (int(x), int(y)), 3, (0, 255, 128), -1)
        return frame

    # watchDog ----------------------------------------------------------------
    def _watch_dog(self, frame) -> None:
        gray = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (21, 21), 0)
        if self._average is None:
            self._average = gray.copy().astype("float")
            return
        cv2.accumulateWeighted(gray, self._average, 0.5)
        delta = cv2.absdiff(gray, cv2.convertScaleAbs(self._average))
        thresh = cv2.dilate(cv2.threshold(delta, 5, 255, cv2.THRESH_BINARY)[1], None, iterations=2)
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        box = next((cv2.boundingRect(c) for c in contours
                    if cv2.contourArea(c) >= self.p.motion_min_area), None)
        now = time.monotonic()
        if box:
            self._motion_box = box
            if now - self._last_motion > 3.0:
                self.motion_pub.publish(String(data=datetime.datetime.now().strftime("%H:%M:%S")))
            self._last_motion = now
        elif now - self._last_motion > 1.0:
            self._motion_box = None

    def _draw_motion(self, frame):
        if self._motion_box:
            x, y, w, h = self._motion_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 220, 255), 2)
            cv2.putText(frame, "motion", (x, max(16, y - 6)), FONT, 0.5, (0, 220, 255), 1,
                        cv2.LINE_AA)
        return frame

    # trackObject -------------------------------------------------------------
    def _begin_track(self, frame, nx: float, ny: float) -> None:
        height, width = frame.shape[:2]
        half = max(12, int(min(width, height) * self.p.track_select_fraction / 2))
        cx, cy = int(nx * width), int(ny * height)
        x = max(0, min(width - 2 * half, cx - half))
        y = max(0, min(height - 2 * half, cy - half))
        w, h = min(2 * half, width - x), min(2 * half, height - y)
        roi = frame[y:y + h, x:x + w]
        if roi.size == 0:
            return
        hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        # Very dark or washed-out pixels have meaningless hue.
        mask = cv2.inRange(hsv_roi, np.array((0., 60., 40.)), np.array((180., 255., 255.)))
        hist = cv2.calcHist([hsv_roi], [0], mask, [16], [0, 180])
        cv2.normalize(hist, hist, 0, 255, cv2.NORM_MINMAX)
        if float(hist.max()) <= 0.0:
            self._track_hist = self._track_window = None
            self.track_locked = False
            self.cv_error = "that area has no strong colour -- pick something more colourful"
            return
        self._track_hist = hist
        self._track_window = (x, y, w, h)
        self.track_locked = True
        self._track_lost = 0
        self.cv_error = ""

    def _reacquire(self, back, width: int, height: int):
        """CamShift only looks near its last window; anything that moves
        faster escapes it for good. Search the whole frame instead."""
        _, best, _, location = cv2.minMaxLoc(cv2.GaussianBlur(back, (31, 31), 0))
        if best < self.p.track_reacquire_min:
            return None
        x, y, w, h = self._track_window
        return (int(max(0, min(width - w, location[0] - w / 2))),
                int(max(0, min(height - h, location[1] - h / 2))), w, h)

    def _track_object(self, frame):
        with self._lock:
            pending, self._track_pending = self._track_pending, None
        if pending is not None:
            self._begin_track(frame, *pending)
        height, width = frame.shape[:2]
        if self._track_hist is None or self._track_window is None:
            cx, cy = width // 2, height // 2
            cv2.drawMarker(frame, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 26, 1)
            cv2.rectangle(frame, (cx - 52, cy - 52), (cx + 52, cy + 52), (255, 255, 255), 1)
            cv2.putText(frame, "aim, then Lock centre  (or tap the object)", (12, 26), FONT,
                        0.55, (255, 255, 255), 1, cv2.LINE_AA)
            return frame
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        back = cv2.calcBackProject([hsv], [0], self._track_hist, [0, 180], 1)
        valid = cv2.inRange(hsv, np.array((0., 60., 40.)), np.array((180., 255., 255.)))
        back = cv2.bitwise_and(back, valid)
        criteria = (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 10, 1)
        try:
            rotated, window = cv2.CamShift(back, self._track_window, criteria)
        except cv2.error:
            self.track_locked = False
            return frame
        x, y, w, h = window
        confidence = float(back[y:y + h, x:x + w].mean()) if w > 2 and h > 2 else 0.0
        if w < 12 or h < 12 or confidence < self.p.track_min_confidence:
            found = self._reacquire(back, width, height)
            if found is not None:
                self._track_window = found
                try:
                    rotated, window = cv2.CamShift(back, self._track_window, criteria)
                    x, y, w, h = window
                    confidence = float(back[y:y + h, x:x + w].mean()) if w > 2 and h > 2 else 0.0
                except cv2.error:
                    confidence = 0.0
        if w >= 12 and h >= 12 and confidence >= self.p.track_min_confidence:
            self._track_window = window
            self.track_locked = True
            self._track_lost = 0
            if self.track_follow:
                error_x = width / 2 - (x + w / 2)
                error_y = height / 2 - (y + h / 2)
                dead = self.p.track_deadzone_px
                pan = self._track_pan.update(error_x) * 0.12 if abs(error_x) > dead else 0.0
                tilt = self._track_tilt.update(error_y) * 0.12 if abs(error_y) > dead else 0.0
                if pan or tilt:
                    self._gimbal(pan, tilt, 140.0)
            cv2.polylines(frame, [cv2.boxPoints(rotated).astype(int)], True, (0, 255, 128), 2)
            cv2.drawMarker(frame, (int(x + w / 2), int(y + h / 2)), (0, 255, 128),
                           cv2.MARKER_CROSS, 18, 2)
            cv2.putText(frame, f"tracking  {confidence:.0f}", (12, 26), FONT, 0.6, (0, 255, 128),
                        1, cv2.LINE_AA)
            return frame
        self._track_lost += 1
        self.track_locked = False
        cv2.putText(frame, "searching..." if self._track_lost <= self.p.track_lost_frames
                    else "target lost", (12, 26), FONT, 0.6, (0, 140, 255), 1, cv2.LINE_AA)
        return frame

    # followDrive -------------------------------------------------------------
    def _set_follow(self, on: bool) -> None:
        """Lidar and gimbal angle only while following; the detectors load once."""
        if on and not self._follow_subs:
            if self.follower is None and cv2 is not None:
                from .follow import Follower
                self.follower = Follower(self.fp, log=self.get_logger().info)
            self._follow_speed = 0.0
            self._follow_info = {}
            self._follow_subs = [
                self.create_subscription(LaserScan, "/scan",
                                         lambda m: setattr(self, "_scan", (m, time.monotonic())),
                                         SENSOR),
                self.create_subscription(JointState, "/joint_states", self._on_joints, 10),
            ]
        elif not on and self._follow_subs:
            for sub in self._follow_subs:
                self.destroy_subscription(sub)
            self._follow_subs = []
            self._scan = None
            if self.follower is not None:
                self.follower.clear()

    def _on_joints(self, msg: JointState) -> None:
        if "pan_joint" not in msg.name or "tilt_joint" not in msg.name:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._joints.append((stamp,
                             math.degrees(msg.position[msg.name.index("pan_joint")]),
                             math.degrees(msg.position[msg.name.index("tilt_joint")])))
        del self._joints[:-60]

    def _joints_at(self, stamp: float) -> tuple[float, float] | None:
        """Gimbal (pan, tilt) joint angles when the frame was captured. Frames
        reach this node a few hundred ms late; aiming from the gimbal's angle
        now would chase where the target was, not where it is."""
        if not self._joints:
            return None
        i = bisect.bisect_right([j[0] for j in self._joints], stamp) - 1
        _, pan, tilt = self._joints[max(0, i)]
        return pan, tilt

    def _on_gimbal_status(self, msg: String) -> None:
        try:
            home = json.loads(msg.data).get("home_joint_deg", {})
        except ValueError:
            return
        if "pan" in home:
            self._home_pan_deg = float(home["pan"])
        try:
            self._directions.update(json.loads(msg.data).get("directions", {}))
        except (ValueError, AttributeError):
            pass

    def _pan_offset(self, joints) -> float:
        """Where the camera pointed, deg off straight ahead, + = left."""
        return 0.0 if joints is None else joints[0] - self._home_pan_deg

    def _lidar_at(self, bearing: float) -> float | None:
        if self._scan is None or time.monotonic() - self._scan[1] > self.p.follow_scan_stale_s:
            return None
        scan = self._scan[0]
        yaw = self._laser_yaw.get(scan.header.frame_id)
        if yaw is None:
            return None
        return nearest_in_sector(robot_points(scan, yaw), bearing, self.p.follow_lidar_half_deg)

    def _follow_drive(self, frame):
        follower = self.follower
        if follower is None:
            return frame
        now = time.monotonic()
        height, width = frame.shape[:2]
        joints = self._joints_at(self._frame_stamp)
        pan_offset = self._pan_offset(joints)
        follower.update(frame, now,
                        lambda: self._lidar_at(follower.bearing(width, pan_offset)))

        target, steer, info = 0.0, self._follow_steer, {}
        if not follower.locked:
            self._follow_lidar, self._follow_lidar_misses = None, 0
        if follower.locked and follower.box is not None and not follower.coasting:
            x, y, w, h = follower.box
            # Turn a fixed fraction of the angle error each frame: converges in
            # a few frames and stays stable with the servo lagging the camera.
            deg_per_px = self.fp.hfov_deg / width
            off_x = (width / 2 - (x + w / 2)) * deg_per_px
            off_y = (height / 2 - (y + h / 2)) * deg_per_px
            dead, gain = self.fp.gimbal_deadzone_deg, self.fp.gimbal_gain
            # Absolute aim from the capture-time angle: a stale frame asks for
            # the same place again rather than adding another step on top.
            if joints is not None and (abs(off_x) > dead or abs(off_y) > dead):
                cap = self.fp.gimbal_step_max_deg
                step_x = max(-cap, min(cap, gain * off_x))
                step_y = max(-cap, min(cap, gain * off_y))
                pan = (90.0 + (joints[0] + step_x) / -self._directions["pan"]
                       if abs(off_x) > dead else math.nan)
                # Measured: a higher tilt angle looks UP on this mount (the
                # camera is inverted and its image rotated 180 deg).
                tilt = (90.0 + (joints[1] + step_y) / -self._directions["tilt"]
                        if abs(off_y) > dead else math.nan)
                self.gimbal_pub.publish(GimbalCommand(mode=GimbalCommand.MOVE, pan=pan, tilt=tilt,
                                                      speed=self.fp.gimbal_speed_dps))
            bearing = follower.bearing(width, pan_offset)
            rel, source, distance = follower.size_rel(), "size", None
            if not follower.ref_dist and follower.kind in ("face", "person") and abs(rel) < 0.15:
                # No lidar reference from the tap: take one now, while the
                # size says the person is at the distance being held.
                measured = self._lidar_at(bearing)
                if measured is not None and self.fp.lidar_min_m <= measured <= self.fp.lidar_max_m:
                    follower.ref_dist = max(self.fp.min_distance_m, measured / (1.0 + rel))
                    self.get_logger().info(f"follow: lidar reference taken, holding "
                                           f"{follower.ref_dist:.2f} m")
            if follower.ref_dist:
                estimate = follower.ref_dist * (1.0 + rel)
                measured = self._lidar_at(bearing)
                last = self._follow_lidar
                # The first lidar reading must agree with the size estimate
                # (so a small object does not borrow the wall behind it); after
                # that, continuity with the last one -- the box size freezes
                # whenever the detector misses, and judging the lidar by a
                # frozen size threw away "3.5 m" as the person walked off.
                if measured is None:
                    agrees = False
                elif last is None:
                    agrees = abs(measured - estimate) <= self.fp.lidar_agree * estimate
                else:
                    agrees = abs(measured - last) <= max(0.3, self.fp.lidar_agree * last)
                if agrees:
                    rel, source, distance = measured / follower.ref_dist - 1.0, "lidar", measured
                    self._follow_lidar, self._follow_lidar_misses = measured, 0
                else:
                    distance = estimate
                    self._follow_lidar_misses += 1
                    if self._follow_lidar_misses >= 5:
                        self._follow_lidar = None
            target, steer = follow_command(rel, bearing, self.fp)
            if target > 0 and follower.too_close(height):
                target = 0.0                     # filling the frame: closer loses it
            info = {"bearing": round(bearing, 1), "rel": round(rel, 2), "source": source,
                    "distance_m": None if distance is None else round(distance, 2),
                    "hold_m": None if not follower.ref_dist else round(follower.ref_dist, 2)}

        # Ease up to speed, but slow down and stop at once.
        dt, self._follow_t = now - self._follow_t, now
        current = self._follow_speed
        if current and target and (current > 0) != (target > 0):
            current = 0.0
        if abs(target) <= abs(current):
            current = target
        else:
            current += math.copysign(min(abs(target) - abs(current), self.fp.accel * dt), target)
        self._follow_speed, self._follow_steer = current, steer
        speed = current if self.cv_drive else 0.0
        self._drive(speed, steer, "follow")
        info.update({"kind": follower.kind, "locked": follower.locked,
                     "coasting": follower.coasting, "note": follower.note,
                     "speed": round(speed, 1), "steer": round(steer, 2)})
        self._follow_info = info
        return self._draw_follow(frame, follower, info)

    def _draw_follow(self, frame, follower, info: dict):
        green, amber, white = (0, 255, 128), (0, 160, 255), (255, 255, 255)
        k = frame.shape[1] / 640.0           # fonts are sized for 640 px
        top = (int(12 * k), int(26 * k))

        def text(s, xy, scale, colour):
            cv2.putText(frame, s, xy, FONT, scale * k, colour, 1, cv2.LINE_AA)

        if not follower.active:
            text("tap a person, face or object to follow", top, 0.8, white)
            return frame
        if follower.coasting and follower.box is not None:
            x, y, w, h = (int(v) for v in follower.box)
            cv2.rectangle(frame, (x, y), (x + w, y + h), amber, 2)
            text(follower.note, top, 0.9, amber)
        elif follower.locked and follower.box is not None:
            x, y, w, h = (int(v) for v in follower.box)
            cv2.rectangle(frame, (x, y), (x + w, y + h), green, 2)
            distance = info.get("distance_m")
            label = follower.kind + (f"  {distance:.1f} m ({info['source']})" if distance
                                     else f"  size {info.get('rel', 0):+.0%}")
            text(label, (x, max(int(16 * k), y - 4)), 0.75, green)
            motion = "look only" if not self.cv_drive else (
                "holding" if not info["speed"] else
                f"{'forward' if info['speed'] > 0 else 'back'} {abs(info['speed']):.0f}%")
            text(f"following  {motion}", top, 0.9, green)
        else:
            text(follower.note or "searching", top, 0.9, amber)
        return frame

    # findlineCV --------------------------------------------------------------
    def _find_line(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, self.line_threshold, 255, cv2.THRESH_BINARY)
        binary = cv2.dilate(cv2.erode(binary, None, iterations=2), None, iterations=2)
        height, width = binary.shape[:2]
        rows = [min(max(0, r), height - 1) for r in (self.line_row_1, self.line_row_2)]
        centers, marks = [], []
        for row in rows:
            indices = np.where(binary[row] == self.line_color)[0]
            if indices.size < 3 or (indices[-1] - indices[0]) > width * 0.8:
                marks.append(None)
                continue
            left, right = int(indices[1]), int(indices[-2])
            centers.append((left + right) // 2)
            marks.append((left, right, row))
        self._line_center = int(sum(centers) / len(centers)) if centers else None
        self._steer(self._line_center, width)

        display = cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR)
        text = "following white line" if self.line_color == 255 else "following black line"
        cv2.putText(display, text, (12, 26), FONT, 0.55, (128, 255, 128), 1, cv2.LINE_AA)
        for mark in marks:
            if mark:
                left, right, row = mark
                cv2.line(display, (0, row), (width, row), (255, 140, 60), 1)
                cv2.line(display, (left, row - 12), (left, row + 12), (255, 140, 60), 2)
                cv2.line(display, (right, row - 12), (right, row + 12), (60, 140, 255), 2)
        if self._line_center is not None:
            cv2.drawMarker(display, (self._line_center, sum(rows) // 2), (0, 0, 255),
                           cv2.MARKER_CROSS, 22, 2)
        return display

    def _steer(self, center, width: int) -> None:
        if not self.cv_drive:
            self._drive(0.0, 0.0)
            return
        if center is None:
            self._drive(0.0, 0.0)          # this car cannot spin back toward it
        elif center > width * 0.72:
            self._drive(self.p.line_turn_speed, -self.p.line_turn_fraction)
        elif center < width * 0.28:
            self._drive(self.p.line_turn_speed, self.p.line_turn_fraction)
        else:
            self._drive(self.p.line_forward_speed, 0.0)

    # -- night vision ----------------------------------------------------------
    def _open_lamp(self) -> None:
        try:
            handle = gpio.chip()
            gpio.lgpio.gpio_claim_output(handle, self.p.night_pin,
                                         0 if self.p.night_active_high else 1)
            self._lamp = handle
            self.night_error = ""
            self.night_reason = "auto" if self.night_auto else "manual"
        except Exception as exc:
            self.night_error = gpio.explain(exc)
            self.get_logger().warning(f"IR illuminator unavailable: {self.night_error}")

    def _set_lamp(self, on: bool) -> bool:
        if self._lamp is None:
            return False
        if on != self.night_on:
            level = int(on) if self.p.night_active_high else int(not on)
            gpio.lgpio.gpio_write(self._lamp, self.p.night_pin, level)
            self.night_on = on
            self._night_changed = time.monotonic()
            self.get_logger().info(f"IR illuminator {'on' if on else 'off'}")
        return True

    def night_command(self, word: str) -> None:
        if word in ("on", "off"):
            self.night_auto = False
            self._set_lamp(word == "on")
            self.night_reason = f"manual {word}"
        elif word == "toggle":
            self.night_auto = False
            self._set_lamp(not self.night_on)
            self.night_reason = f"manual {'on' if self.night_on else 'off'}"
        elif word in ("auto", "manual"):
            self.night_auto = word == "auto"
            self._night_candidate = self._night_since = None
            self.night_reason = word

    def _night_tick(self) -> None:
        if self._lamp is None or not self.night_auto:
            return
        luma = self.luma
        if luma is None:
            self.night_reason = "no image"
            return
        now = time.monotonic()
        if now - self._night_changed < self.p.night_min_hold_s:
            self.night_reason = f"holding ({luma:.0f})"
            return
        if not self.night_on and luma < self.p.night_on_luma:
            want = True
        elif self.night_on and luma > self.p.night_off_luma:
            want = False
        else:
            self._night_candidate = self._night_since = None
            self.night_reason = f"steady ({luma:.0f})"
            return
        if self._night_candidate != want:
            self._night_candidate, self._night_since = want, now
        elapsed = now - (self._night_since or now)
        if elapsed >= self.p.night_dwell_s:
            self._set_lamp(want)
            self._night_candidate = self._night_since = None
            self.night_reason = f"auto {'on' if want else 'off'} ({luma:.0f})"
        else:
            self.night_reason = (f"{'dark' if want else 'light'} "
                                 f"{self.p.night_dwell_s - elapsed:.0f}s ({luma:.0f})")

    # -- status ----------------------------------------------------------------
    def _publish_status(self) -> None:
        processing = self.raw_sub is not None
        camera_up = self.count_publishers(self.p.jpeg_topic) > 0
        fresh = (time.monotonic() - self._last_frame < self.p.stale_s) if processing else camera_up
        topic = self.p.jpeg_topic if self.p.use_compressed else self.p.image_topic
        error = IMPORT_ERROR or ("" if fresh else f"no frames on {topic}")
        status = {
            "camera": {
                "available": fresh and not IMPORT_ERROR,
                "mode": self.mode, "error": error,
                # What the console shows: the processed stream while a mode
                # runs, the camera's own JPEG stream otherwise.
                "fps": (self.fps if processing and fresh else None),   # bridge fills when idle
                "stream": "/vision/image/compressed" if self.mode != "none"
                else self.p.jpeg_topic,
                "color_found": self.color_found, "line_center": self._line_center,
                "threshold": self.line_threshold, "line_row_1": self.line_row_1,
                "line_row_2": self.line_row_2, "line_color": self.line_color,
                "cv_drive": self.cv_drive,
                "luma": None if self.luma is None else round(self.luma, 1),
                "track_locked": self.track_locked, "track_follow": self.track_follow,
                "follow": self._follow_info if self.mode == "followDrive" else {},
                "cv_error": self.cv_error,
            },
            "night": {"available": self._lamp is not None, "on": self.night_on,
                      "auto": self.night_auto,
                      "luma": None if self.luma is None else round(self.luma, 1),
                      "reason": self.night_reason, "error": self.night_error},
        }
        self.status.publish(status, OK if fresh else WARN, error or self.mode)

    def shutdown(self) -> None:
        if self._lamp is not None:
            try:
                self._set_lamp(False)
            except Exception:
                pass


def main(args=None) -> None:
    run(VisionNode, args)


if __name__ == "__main__":
    main()
