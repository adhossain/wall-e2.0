"""
Follow and drive: tap a person, a face or any object in the video and the
car follows it at the distance it was when picked, the way a drone's
follow-me does. The gimbal keeps the target centred; the car steers toward
where the camera points and drives to hold the distance.

What gets tracked depends on where the tap lands: inside a detected face it
is a face, inside a detected person a person, anywhere else a plain object
(a box around the tap).

Costs are what shaped this on a Pi 4. CSRT takes ~200 ms a frame here, so
the frame-to-frame tracker is grayscale KCF on a frame shrunk until the
target is ~64 px (~20 ms). KCF does not follow scale, so distance comes
from a periodic re-measure instead -- the face detector, the people
detector or a template match around the target -- and, for people, from
the lidar at the target's bearing (it scans at leg height). A colour
histogram taken at the tap catches the tracker drifting onto background
and picks the right person when re-acquiring among several.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

HAAR = "/usr/share/opencv4/haarcascades/"
DETECT_WIDTH = 320          # full-frame detection runs at this width
TRACK_SIZE = 64.0           # target's long side, in tracker pixels


@dataclass
class FollowParams:
    hfov_deg: float = 145.0             # wide IR lens: measured ~4.4 px/deg at 640 px
    gimbal_gain: float = 0.8            # fraction of the angle error to aim through
    gimbal_deadzone_deg: float = 2.0
    # The frame-to-frame tracker loses a target that jumps more than ~half
    # its box between frames; 60 deg/s is ~11 px per frame at 12 fps.
    gimbal_speed_dps: float = 60.0
    gimbal_step_max_deg: float = 20.0
    full_lock_bearing_deg: float = 35.0
    gain: float = 120.0                 # speed % per unit of relative distance error
    deadzone: float = 0.12              # +-12 % of the picked distance: hold still
    max_speed: float = 55.0
    reverse: bool = True
    reverse_max: float = 30.0
    accel: float = 80.0                 # speed % per second, speeding up only
    match_max: float = 0.6              # Bhattacharyya distance; above = not the target
    lost_grace_s: float = 1.0           # tracker misses tolerated before "lost"
    learn_rate: float = 0.1             # how fast the stored look follows the target
    learn_max: float = 0.35             # only learn from views at least this close a match
    lidar_agree: float = 0.35           # lidar must agree with the size estimate this well
    lidar_min_m: float = 0.25
    lidar_max_m: float = 4.0
    object_box_fraction: float = 0.22
    # Never hold a target bigger than this share of the frame height, nor
    # closer than min_distance_m by lidar: tapped while close, a person
    # filled 76% of the picture and any step toward the car pushed them out.
    max_hold_fraction: float = 0.55
    min_distance_m: float = 0.6
    too_close_fraction: float = 0.85    # bigger than this: never drive forward
    reacquire_max: float = 0.7          # looser than match_max: back after a while, new angle
    # A face or person the detector has not confirmed for this long is lost:
    # the frame tracker alone happily stays locked on the background where
    # someone stood, and with its fixed box size the car then "holds
    # distance" from an empty spot while the person walks away.
    confirm_s: float = 3.0


def follow_command(rel: float, bearing_deg: float, p: FollowParams) -> tuple[float, float]:
    """(speed %, steer fraction) from the relative distance error (+ = too
    far) and the target bearing (+ = left). Reversing needs opposite lock
    to swing the nose toward the target."""
    speed = 0.0
    if abs(rel) > p.deadzone:
        speed = p.gain * (rel - math.copysign(p.deadzone, rel))
        speed = max(-p.reverse_max if p.reverse else 0.0, min(p.max_speed, speed))
    steer = max(-1.0, min(1.0, bearing_deg / p.full_lock_bearing_deg))
    if speed < 0:
        steer = -steer
    return speed, steer


def _clip_box(box, width: int, height: int):
    x, y, w, h = box
    x = max(0.0, min(width - 2.0, x))
    y = max(0.0, min(height - 2.0, y))
    return x, y, max(2.0, min(w, width - x)), max(2.0, min(h, height - y))


def _expand(box, factor: float, width: int, height: int):
    x, y, w, h = box
    cx, cy = x + w / 2, y + h / 2
    return _clip_box((cx - w * factor / 2, cy - h * factor / 2, w * factor, h * factor),
                     width, height)


def _contains(box, px: float, py: float, margin: float = 1.0) -> bool:
    x, y, w, h = _expand(box, margin, 10 ** 6, 10 ** 6) if margin != 1.0 else box
    return x <= px <= x + w and y <= py <= y + h


def _hist(frame, box, kind: str = "object"):
    """Colour signature of the target. For a person, the middle of the
    torso -- their clothes -- not the whole box, whose sides are background
    that changes with every step; for anything else the inner 70%."""
    x, y, w, h = box
    if kind == "person":
        x, y, w, h = x + 0.25 * w, y + 0.2 * h, 0.5 * w, 0.4 * h
    elif kind == "object":
        x, y, w, h = x + 0.15 * w, y + 0.15 * h, 0.7 * w, 0.7 * h
    x, y, w, h = int(x), int(y), max(2, int(w)), max(2, int(h))
    roi = frame[y:y + h, x:x + w]
    if roi.size == 0:
        return None
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, np.array((0, 40, 30)), np.array((180, 255, 255)))
    hist = cv2.calcHist([hsv], [0, 1], mask, [24, 16], [0, 180, 0, 256])
    if float(hist.sum()) < 20:          # grey or dark: fall back to brightness
        hist = cv2.calcHist([hsv], [2], None, [32], [0, 256])
    cv2.normalize(hist, hist, 1.0, 0.0, cv2.NORM_L1)
    return hist


def _distance(a, b) -> float:
    """Bhattacharyya distance, 0 same .. 1 nothing alike. A colour and a
    brightness-only histogram (grey regions) cannot be compared: not alike."""
    if a is None or b is None or a.shape != b.shape:
        return 1.0
    return float(cv2.compareHist(a, b, cv2.HISTCMP_BHATTACHARYYA))


def _kcf():
    params = cv2.TrackerKCF_Params()
    params.desc_pca = cv2.TrackerKCF_GRAY
    params.desc_npca = cv2.TrackerKCF_GRAY
    params.compress_feature = False
    params.compressed_size = 1
    params.detect_thresh = 0.3          # default 0.5 gave up on every blurred frame
    return cv2.TrackerKCF_create(params)


class Follower:
    """Tracks one tapped target. All boxes are (x, y, w, h) in full-frame pixels."""

    REFINE_S = {"face": 0.3, "person": 1.0, "object": 0.5}
    SEARCH_S = {"face": 0.5, "person": 1.0, "object": 0.5}

    def __init__(self, params: FollowParams, log=None) -> None:
        self.p = params
        self.log = log or (lambda _message: None)
        self.faces = cv2.CascadeClassifier(HAAR + "haarcascade_frontalface_default.xml")
        self.profiles = cv2.CascadeClassifier(HAAR + "haarcascade_profileface.xml")
        self.uppers = cv2.CascadeClassifier(HAAR + "haarcascade_upperbody.xml")
        self.hog = cv2.HOGDescriptor()
        self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
        self.pending: tuple[float, float] | None = None
        self.clear()

    # -- selection -----------------------------------------------------------
    def select(self, nx: float, ny: float) -> None:
        self.pending = (max(0.0, min(1.0, nx)), max(0.0, min(1.0, ny)))

    def clear(self) -> None:
        self.kind = ""
        self.box = None
        self.locked = False
        self.tracker = None
        self.scale = 1.0
        self.hist = None
        self.hist0 = None                    # the look at the tap, never relearned
        self._confirmed_at = 0.0
        self.template_h = 0.0
        self.template = None
        self.ref_size = 0.0
        self.size = 0.0
        self.ref_dist: float | None = None
        self.lost_since: float | None = None
        self._next_refine = 0.0
        self._next_search = 0.0
        self._mismatches = 0
        self._fail_since: float | None = None
        self.note = ""

    @property
    def active(self) -> bool:
        return self.hist is not None

    @property
    def coasting(self) -> bool:
        """Locked, but the tracker has missed the target for a moment: hold
        still rather than drive on a guess."""
        return self.locked and self._fail_since is not None

    # -- per frame -----------------------------------------------------------
    def update(self, frame, now: float, lidar_now) -> None:
        """lidar_now() -> metres at the target's bearing or None; read once at
        the pick as the distance to hold."""
        height, width = frame.shape[:2]
        if self.pending is not None:
            nx, ny = self.pending
            self.pending = None
            self._pick(frame, nx * width, ny * height, now)
            if self.active and self.kind in ("face", "person"):
                d = lidar_now()
                if d is not None and self.p.lidar_min_m <= d <= self.p.lidar_max_m:
                    # Scaled with the size cap, so lidar and size agree on how far.
                    self.ref_dist = max(self.p.min_distance_m, d * self.size / self.ref_size)
                self.log(f"follow: lidar at the tap {'none' if d is None else f'{d:.2f} m'}, "
                         f"holding {'by size only' if not self.ref_dist else f'{self.ref_dist:.2f} m'}")
        if not self.active:
            return
        if self.locked and self.kind in ("face", "person") \
                and now - self._confirmed_at > self.p.confirm_s:
            self.log(f"follow: {self.kind} lost -- the detector has not seen it for "
                     f"{now - self._confirmed_at:.1f} s")
            self.locked = False
            self.lost_since = now
            self._fail_since = None
            self._next_search = now
            self.note = f"{self.kind} lost -- searching"
        if self.locked:
            ok, box = self.tracker.update(self._small(frame))
            if ok:
                s = self.scale
                self.box = _clip_box((box[0] / s, box[1] / s, box[2] / s, box[3] / s),
                                     width, height)
                self._fail_since = None
            elif self._fail_since is None:
                self._fail_since = now
                self.note = f"{self.kind} unsure -- holding"
            if not ok or now >= self._next_refine:
                self._refine(frame, now, tracker_ok=ok)
        elif now >= self._next_search:
            self._next_search = now + self.SEARCH_S[self.kind]
            self._search(frame, now)

    def bearing(self, width: int, pan_offset_deg: float) -> float:
        """Robot bearing of the target, + = left, given where the gimbal points."""
        if self.box is None:
            return pan_offset_deg
        cx = self.box[0] + self.box[2] / 2
        return pan_offset_deg + (0.5 - cx / width) * self.p.hfov_deg

    def size_rel(self) -> float:
        """Relative distance error from apparent size: + = farther than picked."""
        if not self.ref_size or not self.size:
            return 0.0
        return self.ref_size / self.size - 1.0

    # -- internals -----------------------------------------------------------
    def _small(self, frame):
        return cv2.resize(frame, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)

    def _start(self, frame, box, now: float, measure: float | None = None) -> None:
        height, width = frame.shape[:2]
        box = _clip_box(box, width, height)
        self.box = box
        self.scale = min(1.0, TRACK_SIZE / max(box[2], box[3]))
        s = self.scale
        self.tracker = _kcf()
        self.tracker.init(self._small(frame), tuple(int(round(v * s)) for v in box))
        if measure is not None:
            self.size = measure
        self.locked = True
        self.lost_since = None
        self._mismatches = 0
        self._fail_since = None
        self._confirmed_at = now             # every (re)start comes from a detection
        self._next_refine = now + self.REFINE_S[self.kind]

    def _pick(self, frame, px: float, py: float, now: float) -> None:
        self.clear()
        height, width = frame.shape[:2]
        faces = self._detect_faces(frame)
        hit = [b for b in faces if _contains(b, px, py, 1.4)]
        if hit:
            kind, box = "face", min(hit, key=lambda b: b[2] * b[3])
        else:
            people = self._detect_people(frame)
            hit = [b for b in people if _contains(b, px, py)]
            if hit:
                kind, box = "person", min(hit, key=lambda b: b[2] * b[3])
            else:
                half = min(width, height) * self.p.object_box_fraction / 2
                kind, box = "object", (px - half, py - half, 2 * half, 2 * half)
        box = _clip_box(box, width, height)
        self.kind = kind
        self.hist = _hist(frame, box, kind)
        if self.hist is None:
            self.clear()
            return
        self.hist0 = self.hist.copy()
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        x, y, w, h = (int(v) for v in box)
        self.template = gray[y:y + h, x:x + w].copy()
        self.template_h = float(h)
        self.size = float(box[3])
        self.ref_size = min(self.size, self.p.max_hold_fraction * height)
        self._start(frame, box, now)
        self.note = f"locked on a {kind}"
        self.log(f"follow: locked on a {kind} at {[round(v) for v in box]}")

    def _refine(self, frame, now: float, tracker_ok: bool) -> None:
        """Re-measure size, check it is still the target, and learn its look."""
        self._next_refine = now + self.REFINE_S[self.kind]
        height, width = frame.shape[:2]
        found = self._measure(frame, _expand(self.box, 2.0, width, height)) if self.box else None
        if found is not None:
            box, size, distance = found
            self._confirmed_at = now
            self.size = 0.6 * self.size + 0.4 * size if self.size else size
            x, y, w, h = self.box
            moved = math.hypot(box[0] + box[2] / 2 - (x + w / 2), box[1] + box[3] / 2 - (y + h / 2))
            if not tracker_ok or moved > 0.3 * w or abs(box[3] / h - 1.0) > 0.2:
                if not tracker_ok:
                    self.log(f"follow: {self.kind} recovered nearby (match {distance:.2f})")
                self._start(frame, box, now)
                self.note = f"following a {self.kind}"
            self._mismatches = 0
            self._learn(frame, box, distance)
            return
        distance = self._match(frame, self.box)
        if tracker_ok and distance <= self.p.match_max:
            self._mismatches = 0
            self._learn(frame, self.box, distance)
            return
        if tracker_ok:
            self._mismatches += 1
        failed_for = 0.0 if self._fail_since is None else now - self._fail_since
        if self._mismatches >= 3 or failed_for >= self.p.lost_grace_s:
            reason = (f"looks different (match {distance:.2f} > {self.p.match_max})"
                      if self._mismatches >= 3 else f"tracker lost it for {failed_for:.1f} s")
            self.log(f"follow: {self.kind} lost -- {reason}")
            self.locked = False
            self.lost_since = now
            self._fail_since = None
            self._next_search = now
            self.note = f"{self.kind} lost -- searching"

    def _learn(self, frame, box, distance: float) -> None:
        """Drift the stored colours and template toward the current view --
        only from confident views, so it cannot slide onto the background."""
        if distance > self.p.learn_max:
            return
        rate = self.p.learn_rate
        hist = _hist(frame, box, self.kind)
        if hist is not None and hist.shape == self.hist.shape:
            self.hist = cv2.addWeighted(self.hist, 1.0 - rate, hist, rate, 0.0)
            cv2.normalize(self.hist, self.hist, 1.0, 0.0, cv2.NORM_L1)
        if self.template is not None:
            x, y, w, h = (int(v) for v in box)
            view = cv2.cvtColor(frame[y:y + h, x:x + w], cv2.COLOR_BGR2GRAY)
            if view.size:
                view = cv2.resize(view, (self.template.shape[1], self.template.shape[0]))
                self.template = cv2.addWeighted(self.template, 1.0 - rate, view, rate, 0.0)

    def _measure(self, frame, roi):
        """(box, size, match) of the target inside roi by its own kind's detector."""
        if self.kind == "face":
            candidates = self._detect_faces(frame, roi)
        elif self.kind == "person":
            candidates = self._detect_people(frame, roi)
        else:
            candidates = self._match_template(frame, roi)
        if not candidates:
            return None
        cx, cy = self.box[0] + self.box[2] / 2, self.box[1] + self.box[3] / 2
        good = [(b, d) for b in candidates if (d := self._match(frame, b)) <= self.p.match_max]
        if not good:
            return None
        box, distance = min(good, key=lambda item: math.hypot(
            item[0][0] + item[0][2] / 2 - cx, item[0][1] + item[0][3] / 2 - cy))
        return box, float(box[3]), distance

    def _search(self, frame, now: float) -> None:
        if self.kind == "face":
            candidates = self._detect_faces(frame)
        elif self.kind == "person":
            candidates = self._detect_people(frame)
        else:
            candidates = self._match_template(frame, None)
        scored = []
        for box in candidates:
            distance = self._match(frame, box)
            if distance <= self.p.reacquire_max:
                scored.append((distance, box))
        if scored:
            box = min(scored, key=lambda item: item[0])[1]
            self.log(f"follow: {self.kind} found again after "
                     f"{now - (self.lost_since or now):.1f} s")
            self._start(frame, box, now, measure=float(box[3]))
            self.note = f"{self.kind} found again"

    def _match(self, frame, box) -> float:
        """Bhattacharyya distance, 0 same .. 1 nothing alike: the closer of the
        learned look and the look at the tap. Learning only from confident
        views can still drift (up close it saw only part of a person); the
        tap-time look is what a returning target is recognised by."""
        hist = _hist(frame, box, self.kind)
        return min(_distance(self.hist, hist), _distance(self.hist0, hist))

    def too_close(self, frame_height: int) -> bool:
        """Filling most of the frame: one more step and it is out of view."""
        return self.box is not None and self.box[3] >= self.p.too_close_fraction * frame_height

    # -- detectors -------------------------------------------------------------
    def _region(self, frame, roi, width_px: int, min_height: int = 0):
        """Crop (roi or whole frame) and scale to width_px -- or up, to at least
        min_height; returns image, scale, offset."""
        height, width = frame.shape[:2]
        x, y, w, h = (int(v) for v in (roi or (0, 0, width, height)))
        crop = frame[y:y + h, x:x + w]
        s = min(1.0, width_px / max(1, w))
        if min_height and h * s < min_height:
            s = min(3.0, min_height / max(1, h))
        if s != 1.0:
            crop = cv2.resize(crop, None, fx=s, fy=s,
                              interpolation=cv2.INTER_AREA if s < 1.0 else cv2.INTER_LINEAR)
        return crop, s, x, y

    @staticmethod
    def _back(boxes, s: float, ox: int, oy: int) -> list:
        return [(ox + bx / s, oy + by / s, bw / s, bh / s) for bx, by, bw, bh in boxes]

    def _detect_faces(self, frame, roi=None) -> list:
        crop, s, ox, oy = self._region(frame, roi, DETECT_WIDTH if roi is None else 160)
        gray = cv2.equalizeHist(cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY))
        found = list(self.faces.detectMultiScale(gray, 1.15, 4, minSize=(18, 18)))
        if not found:
            found = list(self.profiles.detectMultiScale(gray, 1.15, 4, minSize=(18, 18)))
        return self._back(found, s, ox, oy)

    def _detect_people(self, frame, roi=None) -> list:
        # HOG's smallest person is 128 px tall. At 320x240 a whole person
        # standing a couple of metres away is ~70 px, so upscale: the full
        # frame to 360 px tall, a region round the target to 280.
        crop, s, ox, oy = self._region(frame, roi, DETECT_WIDTH if roi is None else 200,
                                       min_height=360 if roi is None else 280)
        found = []
        if crop.shape[0] >= 128 and crop.shape[1] >= 64:
            rects, _ = self.hog.detectMultiScale(crop, winStride=(8, 8), padding=(8, 8),
                                                 scale=1.06)
            found = list(rects)
        if not found:
            gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
            found = list(self.uppers.detectMultiScale(gray, 1.1, 3, minSize=(40, 40)))
        return self._back(found, s, ox, oy)

    def _match_template(self, frame, roi) -> list:
        if self.template is None or self.template.size == 0:
            return []
        height, width = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        x0, y0, w0, h0 = (int(v) for v in (roi or (0, 0, width, height)))
        area = gray[y0:y0 + h0, x0:x0 + w0]
        # Work at half size: plenty for a match, a quarter of the cost.
        area = cv2.resize(area, None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
        base = self.size / self.template_h if self.template_h and self.size else 1.0
        # Searching the whole frame after a loss: the target may come back much
        # nearer or further away than when it was last seen.
        spread = (0.85, 1.0, 1.18) if roi else (0.5, 0.7, 1.0, 1.4, 2.0)
        best = None
        for factor in (base * f for f in spread):
            t = cv2.resize(self.template, None, fx=0.5 * factor, fy=0.5 * factor,
                           interpolation=cv2.INTER_AREA)
            if t.shape[0] < 8 or t.shape[1] < 8 or t.shape[0] >= area.shape[0] \
                    or t.shape[1] >= area.shape[1]:
                continue
            result = cv2.matchTemplate(area, t, cv2.TM_CCOEFF_NORMED)
            _, score, _, loc = cv2.minMaxLoc(result)
            if best is None or score > best[0]:
                best = (score, loc, t.shape)
        if best is None or best[0] < 0.55:
            return []
        _, (lx, ly), (th, tw) = best
        return [(x0 + lx * 2.0, y0 + ly * 2.0, tw * 2.0, th * 2.0)]
