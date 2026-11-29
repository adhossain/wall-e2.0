"""
Which radar target is the person the camera is tracking, and how far away they are.

The HLK-LD2450 radar sits on the camera head and reports up to three people
(robot frame: distance and bearing, + left) with no identities. The HuskyLens
says who; the head ToF, just under its lens, ranges whatever is in the middle
of the picture. Together:

  1. bearing match: the tracked face's bearing (head pan + its offset in the
     picture) picks the radar target at the same angle (within match_deg);
  2. continuity: between frames -- and while the face is out of view -- the
     radar target nearest the last fused position is kept (people do not jump
     a metre in a tenth of a second);
  3. distance: the head ToF when the target is centred and close (cm-accurate),
     unless it disagrees with the matched radar target by more than
     tof_agree_cm (it is then ranging something else -- a shoulder, the wall
     behind); otherwise the radar's distance.

When the face is lost, the radar track is still followed, so the head can be
turned toward it and the camera can find the face again.

No ROS here: husky_track_node feeds it, and tests drive it directly.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass
class Target:
    x_m: float
    y_m: float
    distance_m: float
    bearing_deg: float
    at: float


def wrap180(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


class PersonFusion:
    def __init__(self, match_deg: float = 10.0, continuity_m: float = 0.6,
                 tof_max_cm: float = 250.0, tof_agree_cm: float = 30.0,
                 track_timeout_s: float = 1.5, px_per_deg: float = 5.0, width_px: int = 320) -> None:
        self.match_deg = match_deg
        self.continuity_m = continuity_m
        self.tof_max_cm = tof_max_cm
        self.tof_agree_cm = tof_agree_cm
        self.track_timeout_s = track_timeout_s
        self.px_per_deg = px_per_deg
        self.width_px = width_px
        self.targets: list[Target] = []
        self.targets_at = 0.0
        self.track: Target | None = None

    def reset(self) -> None:
        self.track = None

    def camera_bearing(self, head_pan_deg: float, x_px: float) -> float:
        """Bearing of a HuskyLens box centre from the robot's nose, + left."""
        return head_pan_deg + (self.width_px / 2.0 - x_px) / self.px_per_deg

    # -- radar ----------------------------------------------------------------
    def update_radar(self, targets: list[dict], now: float) -> None:
        """A radar frame (dicts with x_m, y_m, distance_m, bearing_deg). Keeps the track
        on the target nearest its last position, if one is close enough."""
        self.targets = [Target(t["x_m"], t["y_m"], t["distance_m"], t["bearing_deg"], now)
                        for t in targets]
        self.targets_at = now
        if self.track is not None:
            near = self._nearest(self.track)
            if near is not None:
                self.track = near

    def _nearest(self, ref: Target) -> Target | None:
        best, best_d = None, self.continuity_m
        for t in self.targets:
            d = math.hypot(t.x_m - ref.x_m, t.y_m - ref.y_m)
            if d <= best_d:
                best, best_d = t, d
        return best

    def track_fresh(self, now: float) -> bool:
        return self.track is not None and now - self.track.at <= self.track_timeout_s

    # -- fusion ---------------------------------------------------------------
    def fuse(self, now: float, camera_bearing: float | None, tof_cm: float | None,
             centred: bool) -> dict:
        """camera_bearing: the tracked face/object's bearing, or None if not in view.
        Returns {distance_cm, source (tof|radar|None), bearing_deg, radar_match}."""
        if camera_bearing is not None and self.targets and now - self.targets_at <= 0.5:
            matches = [t for t in self.targets
                       if abs(wrap180(t.bearing_deg - camera_bearing)) <= self.match_deg]
            if matches:
                if len(matches) > 1 and self.track_fresh(now):
                    pick = min(matches, key=lambda t: math.hypot(t.x_m - self.track.x_m,
                                                                 t.y_m - self.track.y_m))
                else:
                    pick = min(matches, key=lambda t: abs(wrap180(t.bearing_deg - camera_bearing)))
                self.track = pick
        if not self.track_fresh(now):
            self.track = None
        radar_cm = None if self.track is None else self.track.distance_m * 100.0
        tof_ok = centred and tof_cm is not None and 0 < tof_cm <= self.tof_max_cm
        if tof_ok and (radar_cm is None or abs(radar_cm - tof_cm) <= self.tof_agree_cm):
            distance, source = tof_cm, "tof"
        elif radar_cm is not None:
            distance, source = radar_cm, "radar"
        else:
            distance, source = None, None
        bearing = (camera_bearing if camera_bearing is not None
                   else self.track.bearing_deg if self.track is not None else None)
        return {"distance_cm": None if distance is None else round(distance),
                "source": source,
                "bearing_deg": None if bearing is None else round(bearing, 1),
                "radar_match": None if self.track is None else
                {"distance_m": self.track.distance_m, "bearing_deg": round(self.track.bearing_deg, 1)}}
