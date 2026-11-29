"""
Keeps a HuskyLens target in the middle of its picture by turning the gimbal.
The HuskyLens and the head ToF sit together on the pan/tilt head (the ToF just
under the lens), so a centred target is also the one the ToF is ranging:
centring is what makes the distance belong to the face.

    /huskylens/results   (in)  the esp32 node's JSON results, ~10 Hz
    /husky_track/command (in)  std_msgs/String:
                                 "id <n>"      follow learned ID n (e.g. a face)
                                 "near <x> <y>" follow whatever is at x,y in the
                                               HuskyLens's 320x240 picture (a tap
                                               on the video), learned or not
                                 "off"         stop following
                                 "pause"       hold still for pause_s -- sent by the
                                               web bridge on every manual gimbal move
    /gimbal/cmd          (out) RELATIVE pan/tilt steps
    /radar/targets       (in)  the human radar's people (person_fusion picks ours)
    /joint_states        (in)  head pan, to turn picture offsets into bearings
    /husky_track/status        target, state (off|tracking|centred|lost|radar|paused|asleep),
                               the error in pixels, and the fused distance:
                               distance_cm + distance_source (tof|radar), bearing_deg

Distance: the head ToF while the target is centred and close, the matched
radar target otherwise (person_fusion). With the face lost, the radar track
is followed: the head turns toward it ("radar" state) so the camera can find
the face again.

It only turns the head. Finding someone who is not in view (scanning) and
driving toward them come later, on top of this.
"""

from __future__ import annotations

import json
import math
import time

from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

from walle_hardware.node_util import (OK, WARN, StatusPublisher, declare, run, slow_when_asleep,
                                      watch_power_mode)
from walle_interfaces.msg import GimbalCommand

from .filters import PID
from .person_fusion import PersonFusion

DEFAULTS = {
    "kp": 0.05,                 # degrees per pixel of error (HuskyLens ~5 px/deg)
    "kd": 0.004,
    "max_step_deg": 6.0,        # per update (~10 Hz)
    "deadband_px": 12.0,        # this close to the middle counts as centred
    "speed_dps": 120.0,
    "pan_sign": 1.0,            # +error (target left / above) -> +pan / +tilt,
    "tilt_sign": 1.0,           # the same convention as the camera tracker
    "lost_s": 1.0,              # no sighting this long -> "lost" (holds still, keeps the target)
    "pause_s": 2.0,             # after a manual gimbal move
    "near_px": 90.0,            # an unlearned target is the box nearest its last place
    # radar assist (person_fusion)
    "radar.enabled": True,
    "radar.match_deg": 10.0,    # radar target this close to the face's bearing = that person
    "radar.continuity_m": 0.6,
    "radar.tof_max_cm": 250.0,  # trust the head ToF up to here
    "radar.tof_agree_cm": 30.0, # ToF this far from the radar target: it is ranging something else
    "radar.follow_lost": True,  # face lost: turn the head toward the radar track
    "radar.min_turn_deg": 3.0,
    "status_hz": 4.0,
}

WIDTH, HEIGHT = 320, 240


class Tracker:
    """The control part, free of ROS so it can be tested on its own."""

    def __init__(self, kp: float, kd: float, max_step: float, deadband: float,
                 near_px: float, pan_sign: float = 1.0, tilt_sign: float = 1.0) -> None:
        self.pan = PID(kp=kp, kd=kd, output_limit=max_step)
        self.tilt = PID(kp=kp, kd=kd, output_limit=max_step)
        self.deadband, self.near_px = deadband, near_px
        self.signs = (pan_sign, tilt_sign)
        self.target_id = None           # learned ID, or 0 = follow by position
        self.last_xy = None             # where the target was last seen
        self.error = None

    def follow_id(self, ident: int) -> None:
        self.target_id, self.last_xy = ident, None
        self._reset()

    def follow_near(self, x: float, y: float) -> None:
        self.target_id, self.last_xy = 0, (x, y)
        self._reset()

    def stop(self) -> None:
        self.target_id, self.last_xy, self.error = None, None, None

    def _reset(self) -> None:
        self.pan.reset()
        self.tilt.reset()
        self.error = None

    def pick(self, objects: list) -> dict | None:
        blocks = [o for o in objects if o.get("kind") == "block"]
        if self.target_id is None:
            return None
        if self.target_id > 0:
            blocks = [o for o in blocks if o.get("id") == self.target_id]
            if not blocks:
                return None
            if self.last_xy is None:
                return max(blocks, key=lambda o: o["w"] * o["h"])   # the biggest = nearest
        if not blocks or self.last_xy is None:
            return None
        lx, ly = self.last_xy
        best = min(blocks, key=lambda o: math.hypot(o["x"] - lx, o["y"] - ly))
        if self.target_id == 0 and math.hypot(best["x"] - lx, best["y"] - ly) > self.near_px:
            return None                 # an unlearned target must not jump to someone else
        return best

    def step(self, objects: list) -> tuple[float, float] | None:
        """One new HuskyLens frame -> (pan, tilt) degrees to turn, (0, 0) when
        centred, or None when the target is not in the picture."""
        target = self.pick(objects)
        if target is None:
            self.error = None
            return None
        self.last_xy = (target["x"], target["y"])
        ex, ey = WIDTH / 2 - target["x"], HEIGHT / 2 - target["y"]
        self.error = (ex, ey)
        pan = self.pan.update(ex) if abs(ex) > self.deadband else 0.0
        tilt = self.tilt.update(ey) if abs(ey) > self.deadband else 0.0
        if not pan:
            self.pan.reset()
        if not tilt:
            self.tilt.reset()
        return pan * self.signs[0], tilt * self.signs[1]


class HuskyTrackNode(Node):
    def __init__(self) -> None:
        super().__init__("husky_track")
        self.p = declare(self, DEFAULTS)
        self.tracker = Tracker(self.p.kp, self.p.kd, self.p.max_step_deg, self.p.deadband_px,
                               self.p.near_px, self.p.pan_sign, self.p.tilt_sign)
        self.gimbal_pub = self.create_publisher(GimbalCommand, "/gimbal/cmd", 10)
        self.status = StatusPublisher(self, "HuskyLens gimbal tracking")
        self.state = "off"
        self.seen_at = 0.0
        self.paused_until = 0.0
        self.sleeping = False
        self.last_frame = None
        self.head_cm = None
        self.name = ""
        self.fusion = PersonFusion(self.p.radar_match_deg, self.p.radar_continuity_m,
                                   self.p.radar_tof_max_cm, self.p.radar_tof_agree_cm)
        self.fused = {"distance_cm": None, "source": None, "bearing_deg": None, "radar_match": None}
        self.head_pan = 0.0
        self.create_subscription(String, "/radar/targets", self._on_radar, 10)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(String, "/huskylens/results", self._on_results, 10)
        self.create_subscription(String, "/husky_track/command", self._on_command, 10)
        watch_power_mode(self, self._on_power)
        slow_when_asleep(self, self.create_timer(1.0 / self.p.status_hz, self._publish_status), 2.0)

    def _on_power(self, sleeping: bool) -> None:
        self.sleeping = sleeping

    def _on_joints(self, msg: JointState) -> None:
        try:
            self.head_pan = math.degrees(msg.position[msg.name.index("pan_joint")])
        except (ValueError, IndexError):
            pass

    def _on_radar(self, msg: String) -> None:
        if not self.p.radar_enabled:
            return
        try:
            self.fusion.update_radar(json.loads(msg.data).get("targets") or [], time.monotonic())
        except (ValueError, KeyError, TypeError):
            pass

    def _fuse(self, target: dict | None, now: float) -> None:
        bearing = None if target is None else self.fusion.camera_bearing(self.head_pan, target["x"])
        head_cm = self.head_cm if isinstance(self.head_cm, (int, float)) else None
        self.fused = self.fusion.fuse(now, bearing, head_cm, self.state == "centred")

    def _follow_radar(self, now: float) -> bool:
        """Face out of view: turn the head toward the radar track. True if it did."""
        if not (self.p.radar_enabled and self.p.radar_follow_lost) or not self.fusion.track_fresh(now):
            return False
        delta = self.fusion.track.bearing_deg - self.head_pan
        if abs(delta) >= self.p.radar_min_turn_deg:
            step = max(-self.p.max_step_deg, min(self.p.max_step_deg, delta)) * self.p.pan_sign
            self.gimbal_pub.publish(GimbalCommand(mode=GimbalCommand.RELATIVE, pan=float(step),
                                                  tilt=0.0, speed=float(self.p.speed_dps)))
        return True

    def _on_command(self, msg: String) -> None:
        words = msg.data.split()
        try:
            if words[0] == "id":
                self.tracker.follow_id(int(words[1]))
            elif words[0] == "near":
                self.tracker.follow_near(float(words[1]), float(words[2]))
            elif words[0] == "off":
                self.tracker.stop()
                self.fusion.reset()
            elif words[0] == "pause":
                self.paused_until = time.monotonic() + self.p.pause_s
                self.tracker._reset()
                return
            else:
                raise ValueError(words[0])
        except (IndexError, ValueError):
            self.get_logger().warning(f"husky_track: bad command {msg.data!r}")
            return
        self.seen_at = time.monotonic()
        self.name = ""
        self.get_logger().info(f"husky_track: {msg.data}")
        self._publish_status()

    def _on_results(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        self.head_cm = data.get("head_cm")
        frame = data.get("frame")
        if frame == self.last_frame:    # the same picture again: nothing new to act on
            return
        self.last_frame = frame
        if self.tracker.target_id is None:
            self.state = "off"
            self.fused = {"distance_cm": None, "source": None, "bearing_deg": None, "radar_match": None}
            return
        now = time.monotonic()
        if self.sleeping:
            self.state = "asleep"
            return
        move = self.tracker.step(data.get("objects") or [])
        if move is None:
            self._fuse(None, now)
            if now - self.seen_at > self.p.lost_s:
                self.state = "radar" if (now >= self.paused_until and self._follow_radar(now)) else "lost"
            return
        self.seen_at = now
        target = self.tracker.pick(data.get("objects") or [])
        self.name = (target or {}).get("name", "") if target else self.name
        if now < self.paused_until:
            self.state = "paused"
            return
        pan, tilt = move
        self.state = "tracking" if (pan or tilt) else "centred"
        self._fuse(target, now)
        if pan or tilt:
            self.gimbal_pub.publish(GimbalCommand(mode=GimbalCommand.RELATIVE, pan=float(pan),
                                                  tilt=float(tilt), speed=float(self.p.speed_dps)))

    def _publish_status(self) -> None:
        t = self.tracker
        target = None if t.target_id is None else ("position" if t.target_id == 0 else t.target_id)
        error = None if t.error is None else [round(t.error[0]), round(t.error[1])]
        status = {"target": target, "name": self.name if t.target_id else "", "state": self.state
                  if t.target_id is not None else "off", "error_px": error,
                  "head_cm": self.head_cm if self.state == "centred" else None,
                  "distance_cm": self.fused["distance_cm"] if t.target_id is not None else None,
                  "distance_source": self.fused["source"] if t.target_id is not None else None,
                  "bearing_deg": self.fused["bearing_deg"] if t.target_id is not None else None,
                  "radar_match": self.fused["radar_match"] if t.target_id is not None else None}
        level = WARN if self.state == "lost" else OK
        self.status.publish(status, level, f"{status['state']}"
                            + (f" on {target}" if target is not None else ""))


def main(args=None) -> None:
    run(HuskyTrackNode, args)


if __name__ == "__main__":
    main()
