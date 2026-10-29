"""
Camera capture, MJPEG streaming and the three OpenCV behaviours.

Two structural changes from the original:

1. Capture, processing and encoding happen in one thread. The original
   handed frames to a second thread while the first kept mutating them,
   which is why overlays sometimes drew on the wrong frame.
2. The stream is broadcast from a single latest-frame slot, so five
   browsers watching costs the same as one. The original re-ran the whole
   generator per client.

Modes: none, findColor, watchDog, findlineCV -- the same names the
original protocol used, so existing clients keep working.
"""

from __future__ import annotations

import datetime
import logging
import threading
import time

import numpy as np

from .. import config
from ..hal import motors, servos
from .filters import PID, Kalman1D

log = logging.getLogger(__name__)

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None

try:
    from picamera2 import Picamera2
    import libcamera
except ImportError:  # pragma: no cover
    Picamera2 = None
    libcamera = None

FONT = 0  # cv2.FONT_HERSHEY_SIMPLEX resolves to 0


class CameraService(threading.Thread):
    daemon = True

    def __init__(self, on_motion=None) -> None:
        super().__init__(name="camera")
        self.available = False
        self.error = ""
        self.mode = "none"
        self.fps = 0.0
        self.luma = None          # mean frame brightness 0-255, the light meter
        self._luma_tick = 0
        self.on_motion = on_motion

        self._picam = None
        self._frame: bytes | None = None
        self._condition = threading.Condition()
        self._running = True
        self._lock = threading.RLock()

        # findColor
        self.color_lower = np.array(config.CV_COLOR_LOWER, dtype=np.uint8)
        self.color_upper = np.array(config.CV_COLOR_UPPER, dtype=np.uint8)
        self.color_found = False
        self._pan_pid = PID(kp=0.045, ki=0.0, kd=0.006, output_limit=6.0)
        self._tilt_pid = PID(kp=0.040, ki=0.0, kd=0.005, output_limit=6.0)
        self._kalman_x = Kalman1D()
        self._kalman_y = Kalman1D()
        self._box = None

        # trackObject -- CamShift on a hue histogram of a user-picked region.
        # CamShift is in core OpenCV; the CSRT/KCF trackers live in
        # opencv-contrib, which is not guaranteed on a Debian package.
        self._track_window = None        # (x, y, w, h)
        self._track_hist = None
        self._track_pending = None       # (nx, ny) click waiting to be applied
        self.track_locked = False
        self._track_lost = 0
        self._track_pan = PID(kp=0.040, ki=0.0, kd=0.006, output_limit=5.0)
        self._track_tilt = PID(kp=0.035, ki=0.0, kd=0.005, output_limit=5.0)

        # watchDog
        self._average = None
        self._motion_box = None
        self._last_motion = 0.0

        # findlineCV
        self.line_threshold = config.CV_LINE_THRESHOLD
        self.line_row_1 = config.CV_LINE_ROW_1
        self.line_row_2 = config.CV_LINE_ROW_2
        self.line_color = config.CV_LINE_COLOR
        self.cv_drive = True
        self.track_follow = True
        self.cv_error = ""
        self._line_center = None
        self._line_marks = None
        self._last_line_side = 0

    # -- lifecycle ---------------------------------------------------------
    def _start_camera(self) -> bool:
        if not config.CAMERA_ENABLED:
            self.error = "disabled in config"
            return False
        if Picamera2 is None:
            self.error = "python3-picamera2 not installed"
            return False
        if cv2 is None:
            self.error = "python3-opencv not installed"
            return False
        try:
            self._picam = Picamera2()
            camera_config = self._picam.create_video_configuration(
                main={"size": (config.CAMERA_WIDTH, config.CAMERA_HEIGHT), "format": "RGB888"},
                transform=libcamera.Transform(
                    hflip=int(config.CAMERA_HFLIP), vflip=int(config.CAMERA_VFLIP)
                ),
                buffer_count=4,
            )
            self._picam.configure(camera_config)
            self._picam.start()
            self.set_daylight_balance(True)
            time.sleep(0.4)
            self.available = True
            return True
        except Exception as exc:
            self.error = f"{exc}"
            log.warning("camera unavailable: %s", exc)
            return False

    def run(self) -> None:
        # Camera enumeration can lose a race at boot: libcamera starts but
        # the sensor driver hasn't registered yet, so Picamera2() throws
        # "list index out of range". Retry a few times before giving up.
        # But don't retry if the camera is deliberately disabled.
        if not config.CAMERA_ENABLED:
            self._start_camera()  # sets self.error for status reporting
            return
        for attempt in range(4):
            if self._start_camera():
                break
            if attempt < 3:
                delay = 2.0 * (attempt + 1)
                log.info("camera retry in %.0f s (%s)", delay, self.error)
                time.sleep(delay)
        if not self.available:
            return
        interval = 1.0 / max(1, config.CAMERA_FPS_LIMIT)
        encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), config.CAMERA_JPEG_QUALITY]
        previous = time.monotonic()

        while self._running:
            start = time.monotonic()
            try:
                frame = self._picam.capture_array()
            except Exception as exc:
                log.warning("capture failed: %s", exc)
                time.sleep(0.5)
                continue
            if frame is None:
                time.sleep(0.05)
                continue

            # Cheap light meter: average a subsampled frame every ~8th pass.
            # This is what drives automatic night vision, so no extra sensor
            # is needed. Subsampling keeps it off the critical path.
            self._luma_tick += 1
            if self._luma_tick % 8 == 0:
                try:
                    self.luma = float(frame[::8, ::8].mean())
                except Exception:
                    pass

            try:
                frame = self._process(frame)
            except Exception as exc:
                # Not debug: a silent failure here looks exactly like "the
                # feature does nothing", which is impossible to diagnose.
                log.warning("CV step failed in mode %s: %s", self.mode, exc,
                            exc_info=True)
                self.cv_error = str(exc)

            ok, buffer = cv2.imencode(".jpg", frame, encode_params)
            if ok:
                with self._condition:
                    self._frame = buffer.tobytes()
                    self._condition.notify_all()

            now = time.monotonic()
            self.fps = round(1.0 / max(1e-3, now - previous), 1)
            previous = now
            remaining = interval - (now - start)
            if remaining > 0:
                time.sleep(remaining)

        try:
            if self._picam:
                self._picam.stop()
                self._picam.close()
        except Exception:
            pass

    def shutdown(self) -> None:
        self._running = False
        with self._condition:
            self._condition.notify_all()

    # -- streaming ---------------------------------------------------------
    def frames(self):
        """Yields multipart JPEG chunks for Flask."""
        boundary = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
        last = None
        while self._running:
            with self._condition:
                if self._frame is last:
                    self._condition.wait(timeout=2.0)
                frame = self._frame
            if frame is None or frame is last:
                continue
            last = frame
            yield boundary + frame + b"\r\n"

    def snapshot(self) -> bytes | None:
        return self._frame

    # -- mode control ------------------------------------------------------
    def set_daylight_balance(self, daylight: bool) -> None:
        """NoIR sensors have no IR-cut filter, so daylight skews pink.

        Fixed gains correct that. Under IR illumination the scene is
        effectively monochrome, so auto white balance is fine there.
        """
        if self._picam is None or config.NIGHT_DAYLIGHT_GAINS is None:
            return
        if not config.NIGHT_VISION_ENABLED:
            return          # hardware IR-cut, or no illuminator: leave AWB alone
        try:
            if daylight:
                self._picam.set_controls({
                    "AwbEnable": False,
                    "ColourGains": tuple(config.NIGHT_DAYLIGHT_GAINS),
                })
            else:
                self._picam.set_controls({"AwbEnable": True})
        except Exception as exc:
            log.debug("white balance adjust failed: %s", exc)

    def set_mode(self, mode: str) -> None:
        with self._lock:
            if mode == self.mode:
                return
            self.mode = mode
            self._average = None
            self._box = None
            self._motion_box = None
            self._line_center = None
            self._track_pending = None
            self.track_locked = False
            self._pan_pid.reset()
            self._tilt_pid.reset()
        if mode == "none":
            motors.stop()
        if mode == "findlineCV":
            servos.controller().move_to(config.CH_TILT, 60)

    def select_target(self, nx: float, ny: float) -> None:
        """Pick the object to follow from a click on the video.

        Coordinates are normalised 0-1 so the browser does not need to know
        the capture resolution.
        """
        with self._lock:
            self._track_pending = (max(0.0, min(1.0, nx)), max(0.0, min(1.0, ny)))
            self.track_locked = False
            self._track_lost = 0
            self._track_pan.reset()
            self._track_tilt.reset()

    def select_centre(self) -> None:
        """Lock onto whatever is in the middle of the frame.

        Aiming the robot and pressing a button is far more reliable than
        tapping a moving video on a phone, and it works even if the browser
        cannot deliver the tap.
        """
        self.select_target(0.5, 0.5)

    def clear_target(self) -> None:
        with self._lock:
            self._track_window = None
            self._track_hist = None
            self._track_pending = None
            self.track_locked = False

    def set_color_target(self, h: int, s: int, v: int) -> None:
        """Centre an HSV window on a colour picked in the UI."""
        with self._lock:
            self.color_lower = np.array(
                [max(0, h - 15), max(0, s - 90), max(0, v - 90)], dtype=np.uint8
            )
            self.color_upper = np.array(
                [min(179, h + 15), min(255, s + 90), min(255, v + 90)], dtype=np.uint8
            )

    def status(self) -> dict:
        return {
            "available": self.available,
            "mode": self.mode,
            "fps": self.fps,
            "error": self.error,
            "color_found": self.color_found,
            "line_center": self._line_center,
            "threshold": self.line_threshold,
            "line_row_1": self.line_row_1,
            "line_row_2": self.line_row_2,
            "line_color": self.line_color,
            "cv_drive": self.cv_drive,
            "luma": None if self.luma is None else round(self.luma, 1),
            "track_locked": self.track_locked,
            "track_follow": self.track_follow,
            "cv_error": self.cv_error,
        }

    # -- processing --------------------------------------------------------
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
        return frame

    # findColor ------------------------------------------------------------
    def _find_color(self, frame) -> None:
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, self.color_lower, self.color_upper)
        mask = cv2.erode(mask, None, iterations=2)
        mask = cv2.dilate(mask, None, iterations=2)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        if not contours:
            self.color_found = False
            self._box = None
            return

        largest = max(contours, key=cv2.contourArea)
        (x, y), radius = cv2.minEnclosingCircle(largest)
        if radius < 8:
            self.color_found = False
            self._box = None
            return

        self.color_found = True
        self._box = (x, y, radius)

        smooth_x = self._kalman_x.update(x)
        smooth_y = self._kalman_y.update(y)
        error_x = (config.CAMERA_WIDTH / 2) - smooth_x
        error_y = (config.CAMERA_HEIGHT / 2) - smooth_y

        controller = servos.controller()
        if abs(error_x) > 18:
            controller.move_relative(config.CH_PAN, self._pan_pid.update(error_x) * 0.1, speed=90)
        if abs(error_y) > 18:
            controller.move_relative(config.CH_TILT, -self._tilt_pid.update(error_y) * 0.1, speed=90)

    def _draw_color(self, frame):
        label = "target locked" if self.color_found else "searching"
        cv2.putText(frame, label, (12, 26), FONT, 0.6, (255, 255, 255), 1, cv2.LINE_AA)
        if self._box:
            x, y, radius = self._box
            cv2.circle(frame, (int(x), int(y)), int(radius), (0, 255, 128), 2)
            cv2.circle(frame, (int(x), int(y)), 3, (0, 255, 128), -1)
        return frame

    # watchDog -------------------------------------------------------------
    def _watch_dog(self, frame) -> None:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        gray = cv2.GaussianBlur(gray, (21, 21), 0)
        if self._average is None:
            self._average = gray.copy().astype("float")
            return
        cv2.accumulateWeighted(gray, self._average, 0.5)
        delta = cv2.absdiff(gray, cv2.convertScaleAbs(self._average))
        thresh = cv2.threshold(delta, 5, 255, cv2.THRESH_BINARY)[1]
        thresh = cv2.dilate(thresh, None, iterations=2)
        contours, _ = cv2.findContours(thresh, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        box = None
        for contour in contours:
            if cv2.contourArea(contour) < config.CV_MOTION_MIN_AREA:
                continue
            box = cv2.boundingRect(contour)
            break

        now = time.monotonic()
        if box:
            self._motion_box = box
            if now - self._last_motion > 3.0 and self.on_motion:
                try:
                    self.on_motion(datetime.datetime.now())
                except Exception:
                    pass
            self._last_motion = now
        elif now - self._last_motion > 1.0:
            self._motion_box = None

    def _draw_motion(self, frame):
        if self._motion_box:
            x, y, w, h = self._motion_box
            cv2.rectangle(frame, (x, y), (x + w, y + h), (0, 220, 255), 2)
            cv2.putText(frame, "motion", (x, max(16, y - 6)), FONT, 0.5,
                        (0, 220, 255), 1, cv2.LINE_AA)
        return frame

    # trackObject ----------------------------------------------------------
    def _begin_track(self, frame, nx: float, ny: float) -> None:
        """Build a hue histogram from a box around the click."""
        height, width = frame.shape[:2]
        half = max(12, int(min(width, height) * config.TRACK_SELECT_FRACTION / 2))
        cx, cy = int(nx * width), int(ny * height)
        x = max(0, min(width - 2 * half, cx - half))
        y = max(0, min(height - 2 * half, cy - half))
        w = min(2 * half, width - x)
        h = min(2 * half, height - y)

        roi = frame[y:y + h, x:x + w]
        if roi.size == 0:
            return
        hsv_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
        # Ignore very dark or washed-out pixels: their hue is meaningless
        # and would poison the histogram.
        mask = cv2.inRange(hsv_roi, np.array((0., 60., 40.)), np.array((180., 255., 255.)))
        hist = cv2.calcHist([hsv_roi], [0], mask, [16], [0, 180])
        cv2.normalize(hist, hist, 0, 255, cv2.NORM_MINMAX)

        if float(hist.max()) <= 0.0:
            # Every pixel was too dark or too grey for hue to mean anything.
            # Saying so beats locking onto nothing and looking broken.
            self._track_hist = None
            self._track_window = None
            self.track_locked = False
            self.cv_error = "that area has no strong colour -- pick something more colourful"
            log.info("track select rejected: no saturated pixels in the region")
            return

        self._track_hist = hist
        self._track_window = (x, y, w, h)
        self.track_locked = True
        self._track_lost = 0
        self.cv_error = ""
        log.info("tracking target selected at (%d,%d) size %dx%d", x, y, w, h)

    def _reacquire(self, back):
        """Search the whole frame for the target's colour.

        CamShift only looks near its previous window, so anything that moves
        faster than the window is wide escapes it permanently. When that
        happens, blur the back-projection and take the strongest blob
        anywhere in frame, which lets the tracker recover instead of sitting
        on the last known position forever.
        """
        blurred = cv2.GaussianBlur(back, (31, 31), 0)
        _, best, _, location = cv2.minMaxLoc(blurred)
        if best < config.TRACK_REACQUIRE_MIN:
            return None
        x, y, w, h = self._track_window
        nx = int(max(0, min(config.CAMERA_WIDTH - w, location[0] - w / 2)))
        ny = int(max(0, min(config.CAMERA_HEIGHT - h, location[1] - h / 2)))
        return (nx, ny, w, h)

    def _track_object(self, frame):
        with self._lock:
            pending = self._track_pending
            self._track_pending = None
        if pending is not None:
            self._begin_track(frame, *pending)

        if self._track_hist is None or self._track_window is None:
            # Crosshair so you can aim the robot and use "Lock centre",
            # which needs no tapping at all.
            height, width = frame.shape[:2]
            cx, cy = width // 2, height // 2
            cv2.drawMarker(frame, (cx, cy), (255, 255, 255), cv2.MARKER_CROSS, 26, 1)
            cv2.rectangle(frame, (cx - 52, cy - 52), (cx + 52, cy + 52),
                          (255, 255, 255), 1)
            cv2.putText(frame, "aim, then Lock centre  (or tap the object)",
                        (12, 26), FONT, 0.55, (255, 255, 255), 1, cv2.LINE_AA)
            return frame

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        back = cv2.calcBackProject([hsv], [0], self._track_hist, [0, 180], 1)
        # Suppress dark and washed-out pixels, whose hue is meaningless.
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

        if w < 12 or h < 12 or confidence < config.TRACK_MIN_CONFIDENCE:
            # Lost it nearby: try to find it anywhere in frame.
            found = self._reacquire(back)
            if found is not None:
                self._track_window = found
                try:
                    rotated, window = cv2.CamShift(back, self._track_window, criteria)
                    x, y, w, h = window
                    confidence = (float(back[y:y + h, x:x + w].mean())
                                  if w > 2 and h > 2 else 0.0)
                except cv2.error:
                    confidence = 0.0

        if w >= 12 and h >= 12 and confidence >= config.TRACK_MIN_CONFIDENCE:
            self._track_window = window
            self.track_locked = True
            self._track_lost = 0
            self._steer_gimbal(x + w / 2, y + h / 2)
            points = cv2.boxPoints(rotated).astype(int)
            cv2.polylines(frame, [points], True, (0, 255, 128), 2)
            cv2.drawMarker(frame, (int(x + w / 2), int(y + h / 2)), (0, 255, 128),
                           cv2.MARKER_CROSS, 18, 2)
            cv2.putText(frame, f"tracking  {confidence:.0f}", (12, 26), FONT, 0.6,
                        (0, 255, 128), 1, cv2.LINE_AA)
            return frame

        self._track_lost += 1
        self.track_locked = False
        cv2.putText(frame, "searching…" if self._track_lost <= config.TRACK_LOST_FRAMES
                    else "target lost", (12, 26), FONT, 0.6, (0, 140, 255), 1, cv2.LINE_AA)
        return frame

    def _steer_gimbal(self, cx: float, cy: float) -> None:
        """Pan and tilt to bring the target back to the centre."""
        if not self.track_follow:
            return
        error_x = (config.CAMERA_WIDTH / 2) - cx
        error_y = (config.CAMERA_HEIGHT / 2) - cy
        controller = servos.controller()
        if abs(error_x) > config.TRACK_DEADZONE_PX:
            controller.move_relative(config.CH_PAN,
                                     self._track_pan.update(error_x) * 0.12, speed=140)
        if abs(error_y) > config.TRACK_DEADZONE_PX:
            controller.move_relative(config.CH_TILT,
                                     -self._track_tilt.update(error_y) * 0.12, speed=140)

    # findlineCV -----------------------------------------------------------
    def _find_line(self, frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        _, binary = cv2.threshold(gray, self.line_threshold, 255, cv2.THRESH_BINARY)
        binary = cv2.erode(binary, None, iterations=2)
        binary = cv2.dilate(binary, None, iterations=2)

        height = binary.shape[0]
        row_1 = min(max(0, self.line_row_1), height - 1)
        row_2 = min(max(0, self.line_row_2), height - 1)
        centers = []
        marks = []

        for row in (row_1, row_2):
            indices = np.where(binary[row] == self.line_color)[0]
            if indices.size < 3 or (indices[-1] - indices[0]) > frame.shape[1] * 0.8:
                marks.append(None)
                continue
            left, right = int(indices[1]), int(indices[-2])
            centers.append((left + right) // 2)
            marks.append((left, right, row))

        self._line_marks = marks
        self._line_center = int(sum(centers) / len(centers)) if centers else None
        self._steer(self._line_center)

        display = cv2.cvtColor(binary, cv2.COLOR_GRAY2BGR)
        text = "following white line" if self.line_color == 255 else "following black line"
        cv2.putText(display, text, (12, 26), FONT, 0.55, (128, 255, 128), 1, cv2.LINE_AA)
        for mark in marks:
            if not mark:
                continue
            left, right, row = mark
            cv2.line(display, (0, row), (display.shape[1], row), (255, 140, 60), 1)
            cv2.line(display, (left, row - 12), (left, row + 12), (255, 140, 60), 2)
            cv2.line(display, (right, row - 12), (right, row + 12), (60, 140, 255), 2)
        if self._line_center is not None:
            middle = (row_1 + row_2) // 2
            cv2.drawMarker(display, (self._line_center, middle), (0, 0, 255),
                           cv2.MARKER_CROSS, 22, 2)
        return display

    def _steer(self, center) -> None:
        if not self.cv_drive:
            motors.stop()
            return
        width = config.CAMERA_WIDTH
        if center is None:
            # Lost the line: rotate back toward the side it left on.
            if self._last_line_side < 0:
                motors.drive(config.CV_TURN_SPEED, "spinleft")
            elif self._last_line_side > 0:
                motors.drive(config.CV_TURN_SPEED, "spinright")
            else:
                motors.stop()
            return
        if center > width * 0.72:
            self._last_line_side = 1
            motors.drive(config.CV_TURN_SPEED, "right")
        elif center < width * 0.28:
            self._last_line_side = -1
            motors.drive(config.CV_TURN_SPEED, "left")
        else:
            self._last_line_side = 0
            motors.drive(config.CV_FORWARD_SPEED, "mid")


_service: CameraService | None = None
_lock = threading.Lock()


def service(on_motion=None) -> CameraService:
    global _service
    with _lock:
        if _service is None:
            item = CameraService(on_motion=on_motion)
            item.start()
            _service = item
    return _service
