"""
The autonomous modes, all served by one worker thread.

Only one behaviour runs at a time; starting a new one stops the previous
one and always leaves the motors stopped. The original could leave a
behaviour thread driving the tracks after you switched modes, which is
how a robot ends up under the sofa.

`steady` was declared in the original web protocol but never implemented
(the handler called a method that did not exist and threw). It works here
using the MPU6050.
"""

from __future__ import annotations

import logging
import threading
import time

from . import config
from .hal import (cliff, encoders, gpio_devices, imu, lidar, motors, servos,
                  steering)

log = logging.getLogger(__name__)

MODES = ("none", "avoid", "keepDistance", "steady")


class BehaviourEngine(threading.Thread):
    daemon = True

    def __init__(self) -> None:
        super().__init__(name="behaviours")
        self.mode = "none"
        self.detail = ""
        self.distance_cm: float | None = None
        self._running = True
        self._wake = threading.Event()
        self._lock = threading.RLock()
        self._steady_base = None
        self._stall_mark: float | None = None
        self._stall_since = 0.0
        self._commit_side: str | None = None
        self._commit_until = 0.0
        self._failed_turns = 0

    # -- control -----------------------------------------------------------
    def start_mode(self, mode: str) -> bool:
        if mode not in MODES:
            return False
        with self._lock:
            if mode == self.mode:
                return True
            self.mode = mode
            self.detail = ""
            self._steady_base = None
        motors.stop()
        if mode == "none":
            self._wake.clear()
        else:
            self._wake.set()
        return True

    def stop(self) -> None:
        self.start_mode("none")
        motors.stop()

    def status(self) -> dict:
        return {"mode": self.mode, "detail": self.detail, "distance": self.distance_cm}

    # -- loop --------------------------------------------------------------
    def run(self) -> None:
        while self._running:
            if self.mode == "none":
                self._wake.wait(0.2)
                continue
            try:
                handler = getattr(self, f"_step_{self.mode}", None)
                if handler:
                    handler()
                else:
                    time.sleep(0.1)
            except Exception as exc:
                log.warning("behaviour %s failed: %s", self.mode, exc)
                self.detail = str(exc)
                self.start_mode("none")
        motors.stop()

    def shutdown(self) -> None:
        self._running = False
        self._wake.set()

    # -- shared movement helpers -------------------------------------------
    def _back_off(self, speed: float, seconds: float, steer: float = 0.0) -> bool:
        """Reverse for a while, watching the rear sensor.

        The behaviours used to back up blind, which is what the rear HC-SR04
        was fitted for. Returns False if something is close behind, or if
        the rear sensor is fitted but not trustworthy -- an unhealthy sensor
        reports open space, so believing it means reversing into whatever is
        actually there.
        """
        ranger = gpio_devices.ranger()
        motors.steer(-abs(speed), steering.angle_for_fraction(steer))
        deadline = time.time() + seconds
        while time.time() < deadline:
            if ranger.rear is not None:
                behind = ranger.value("rear")
                if behind is None:
                    # The rear sonar on this car drops out intermittently.
                    # Refusing to reverse without it strands the robot: the
                    # three-point turn needs reverse, so a dead rear sonar
                    # used to mean it could never get out of a dead end.
                    # The lidar sees behind too -- that is what it is for.
                    behind = self._lidar_behind_cm()
                if behind is None or behind <= config.AVOID_REAR_STOP_CM:
                    motors.stop()
                    self.detail = ("something behind" if behind is not None
                                   else "nothing can see behind")
                    return False
            time.sleep(0.02)
        motors.stop()
        return True

    # -- obstacle avoidance ------------------------------------------------
    def _creep(self, speed: float, seconds: float, floor_cm: float) -> bool:
        """Drive forward for a while, watching the ranger the whole time.

        Returns False the instant something comes within floor_cm. This is
        the difference between avoiding obstacles and hitting them: the
        distance is checked every 20 ms during motion rather than once
        before a blind burst of driving.
        """
        ranger = gpio_devices.ranger()
        edge = cliff.sensor()
        motors.drive(speed, "mid")
        deadline = time.time() + seconds
        while time.time() < deadline:
            if self._stalled():
                motors.stop()
                self.detail = "stuck -- something no sensor can see"
                log.warning("avoid: wheels driving but the car is not moving; "
                            "treating it as an obstacle the sensors miss")
                return False
            # Checked first and every 20 ms: the beam lands 22.3 cm ahead and
            # the tank slides 8 cm after braking, so the margin is real but
            # not generous. Sonar sees obstacles; only this sees a drop.
            if not edge.safe_to_advance():
                motors.stop()
                self.detail = ("cliff ahead" if edge.detected
                               else edge.status()["fault"] or "cliff sensor unavailable")
                return False
            distance = ranger.value()
            if distance is None:
                motors.stop()          # lost the sensor mid-move: stop now
                return False
            if distance <= floor_cm:
                motors.stop()
                return False
            time.sleep(0.02)
        return True

    def _stalled(self) -> bool:
        """Is the car being driven but not moving?

        Catches what no beam can: a doorsill, a cable, a chair leg under the
        scan plane, glass the lidar looks straight through.

        The state lives on the engine, NOT in the caller, because _creep
        drives in 0.2 s bursts and the first version restarted its clock on
        every one -- so it never reached the window it needed and could
        never fire at all. What matters is how long the car has gone without
        moving, across however many bursts that spans.
        """
        try:
            travelled = sum(encoders.device().distance()) / 2.0
        except Exception:
            self._stall_mark = None       # no encoders: judge nothing
            return False
        now = time.time()
        if (self._stall_mark is None
                or abs(travelled - self._stall_mark) >= config.AVOID_STALL_M):
            self._stall_mark = travelled
            self._stall_since = now
            return False
        return now - self._stall_since >= config.AVOID_STALL_WINDOW_S

    def _stall_reset(self) -> None:
        """Forget the stall history -- after a turn, or a mode change."""
        self._stall_mark = None
        self._stall_since = time.time()

    def _lidar_behind_cm(self) -> float | None:
        """Clearance behind from the lidar, in cm, or None if it cannot see."""
        device = lidar.device()
        if not device.available:
            return None
        nearest = device.nearest_in_sector(180.0, config.AVOID_SECTOR_WIDTH_DEG)
        if nearest is None:
            return config.LIDAR_MAX_RANGE_M * 100.0      # nothing in range
        return max(0.0, nearest - config.LIDAR_REAR_M) * 100.0

    def _best_gap(self) -> tuple[float, float]:
        """(bearing, clearance_cm) of the most open direction ahead.

        A fan of probes rather than a left/right pair: the open way out is
        often not at +/-45, and a single blocked probe used to decide the
        whole turn. Bearings are robot-frame, positive left.
        """
        device = lidar.device()
        if not device.available:
            return 0.0, 0.0
        far = config.LIDAR_MAX_RANGE_M
        step = config.AVOID_FAN_STEP_DEG
        readings = []
        for bearing in range(-config.AVOID_FAN_DEG, config.AVOID_FAN_DEG + 1, step):
            found = device.nearest_in_sector(float(bearing), config.AVOID_FAN_WIDTH_DEG)
            readings.append((float(bearing), far if found is None else found))

        # Among the directions that are actually clear, take the one closest
        # to straight ahead. Taking the roomiest instead means ties -- and
        # "nothing in range" ties constantly -- are settled by whichever the
        # loop happened to try first, which was always the hard-right end of
        # the fan. That turned the robot hard right away from a gap sitting
        # 15 degrees to its left.
        clear_enough = config.AVOID_CLEAR_CM / 100.0
        good = [(b, r) for b, r in readings if r >= clear_enough]
        if good:
            bearing, reach = min(good, key=lambda item: abs(item[0]))
        else:
            # Boxed in: nowhere is clear, so take the roomiest there is.
            bearing, reach = max(readings, key=lambda item: item[1])
        return bearing, reach * 100.0

    def _look_around(self) -> tuple[float, float]:
        """Clearance to the left and right, in cm, or (0, 0) if unknown.

        The tracked version pivoted the robot to look each way. This chassis
        cannot pivot, and does not need to: the lidar already sees every
        direction at once, so looking costs nothing and the robot never has
        to give up ground to find out where the space is.
        """
        device = lidar.device()
        if not device.available:
            return 0.0, 0.0
        bearing = config.AVOID_SECTOR_DEG
        width = config.AVOID_SECTOR_WIDTH_DEG
        left = device.nearest_in_sector(+bearing, width)
        right = device.nearest_in_sector(-bearing, width)
        # None means nothing within range in that sector, i.e. wide open.
        far = config.LIDAR_MAX_RANGE_M
        return ((left if left is not None else far) * 100.0,
                (right if right is not None else far) * 100.0)

    def _reverse_until_clear(self, steer: float) -> bool:
        """Reverse on lock until the way ahead opens, or the rear fills up.

        Returns False only if it could not reverse at all. The caller wants
        the nose swung off whatever it is facing; how long that takes
        depends on how deep into the corner it got, so it is measured
        rather than assumed.
        """
        ranger = gpio_devices.ranger()
        device = lidar.device()
        speed = config.AVOID_SLOW_SPEED
        motors.steer(-abs(speed), steering.angle_for_fraction(steer))
        started = time.time()
        moved = False
        while time.time() - started < config.AVOID_REVERSE_MAX_S:
            if self.mode != "avoid":
                break
            behind = ranger.value("rear") if ranger.rear is not None else None
            if behind is None:
                behind = self._lidar_behind_cm()
            if behind is not None and behind <= config.AVOID_REAR_STOP_CM:
                break                      # out of room behind
            moved = True
            if time.time() - started >= config.AVOID_REVERSE_S:
                # Far enough to be worth asking: has the nose come clear?
                ahead = (device.nearest_in_sector(0.0, 25.0)
                         if device.available else None)
                if ahead is None or ahead * 100.0 > config.AVOID_CLEAR_CM:
                    break
            time.sleep(0.02)
        motors.stop()
        self.detail = f"reversed {time.time() - started:.1f} s to swing clear"
        return moved

    def _turn_toward(self, side: str, bearing: float, clearance_cm: float) -> None:
        """Three-point turn to swing the nose toward `side`.

        A car rotates one way going forward and the other way going back for
        the same steering angle, so the two legs use OPPOSITE lock and both
        rotate the same way -- reverse on right lock then forward on left
        lock both swing the nose left. Pivoting, which the tracks did here,
        is refused by this chassis.
        """
        fraction = config.AVOID_STEER_FRACTION
        toward = fraction if side == "left" else -fraction

        # Reverse on opposite lock until the nose has actually swung clear,
        # not for a fixed time. A fixed 1.2 s leg backs up about 15 cm,
        # which is not enough to clear a corner -- so the forward leg was
        # refused by the same wall every time and the car sat oscillating
        # with half a metre of free space behind it. Reversing on lock is
        # what rotates the car, so the thing to watch is the way ahead.
        if not self._reverse_until_clear(-toward):
            self.detail = "no room behind to turn"
            self._failed_turns += 1
            self._commit_side = None      # that way is no good, re-choose
            return
        # Then forward on the lock we want, with the guards watching.
        motors.steer(config.AVOID_SLOW_SPEED, steering.angle_for_fraction(toward))
        deadline = time.time() + config.AVOID_FORWARD_S
        while time.time() < deadline and self.mode == "avoid":
            if not cliff.sensor().safe_to_advance() or motors.blocked_reason():
                break
            time.sleep(0.02)
        motors.stop()
        steering.set_angle(0.0)
        self._stall_reset()
        # Did it buy us anything? If the way ahead is open now, the turn
        # worked and the next approach starts fresh.
        device = lidar.device()
        ahead = device.nearest_in_sector(0.0, 25.0) if device.available else None
        if ahead is None or ahead * 100.0 > config.AVOID_STOP_CM:
            self._failed_turns = 0
        else:
            self._failed_turns += 1
            if self._failed_turns >= 3:
                # Three goes that way and still boxed in: try the other.
                self._commit_side = "right" if side == "left" else "left"
                self._commit_until = time.time() + config.AVOID_COMMIT_S
                self._failed_turns = 0

    def _step_avoid(self) -> None:
        ranger = gpio_devices.ranger()
        edge = cliff.sensor()
        distance = ranger.value()
        self.distance_cm = distance

        # A drop outranks an obstacle: driving into a wall is a scratch,
        # driving off a table is the end of the robot.
        if not edge.safe_to_advance():
            motors.stop()
            if edge.detected:
                self.detail = "cliff -- backing away"
                self._back_off(config.AVOID_SLOW_SPEED, config.CLIFF_BACKUP_SECONDS)
                self._look_around()
            else:
                self.detail = edge.status()["fault"] or "cliff sensor unavailable"
                time.sleep(0.4)
            return

        if distance is None:
            # No trustworthy reading. Never drive on a guess: an unhealthy
            # sensor reports open space, so guessing means driving into
            # whatever is actually there.
            ranger_status = ranger.status()
            self.detail = ranger_status["fault"] or "waiting for ultrasonic"
            motors.stop()
            time.sleep(0.4)
            return

        # Too close already: back off before doing anything else.
        if distance <= config.AVOID_STOP_CM:
            self.detail = f"backing up ({distance:.0f} cm)"
            motors.stop()
            self._back_off(config.AVOID_SPEED, 0.5)
            time.sleep(0.2)

        elif distance >= config.AVOID_CLEAR_CM:
            # Clear ahead: creep forward, but abort the moment that changes.
            self.detail = f"clear ({distance:.0f} cm)"
            if self._creep(config.AVOID_SPEED, 0.25, config.AVOID_SLOW_CM):
                return
            self.detail = "obstacle ahead"

        else:
            # In the middle band: approach slowly rather than at full speed.
            self.detail = f"slowing ({distance:.0f} cm)"
            if self._creep(config.AVOID_SLOW_SPEED, 0.2, config.AVOID_STOP_CM):
                return

        # Something is in the way. Look both ways -- free, with the lidar --
        # and three-point turn toward whichever side has more room.
        motors.stop()
        bearing, clearance = self._best_gap()
        if clearance == 0.0:
            # No lidar: nothing to choose between, and no way to look
            # without driving somewhere. Back off and let the next tick try.
            self.detail = "no lidar -- backing off"
            self._back_off(config.AVOID_SLOW_SPEED, 0.6)
            return

        now = time.time()
        if self._commit_side and now < self._commit_until:
            side = self._commit_side          # see it through, do not dither
        else:
            side = "left" if bearing > 0 else "right"
            self._commit_side = side
            self._commit_until = now + config.AVOID_COMMIT_S
        self.detail = (f"gap {clearance:.0f} cm at {bearing:+.0f} deg, "
                       f"going {side}")
        self._turn_toward(side, bearing, clearance)
        time.sleep(0.15)

    # -- follow at a fixed distance ---------------------------------------
    def _step_keepDistance(self) -> None:
        ranger = gpio_devices.ranger()
        distance = ranger.value()
        self.distance_cm = distance
        if distance is None:
            self.detail = ranger.status()["fault"] or "waiting for ultrasonic"
            motors.stop()
            time.sleep(0.4)
            return

        target = config.KEEP_DISTANCE_CM
        tolerance = config.KEEP_DISTANCE_TOLERANCE_CM
        error = distance - target

        if abs(error) <= tolerance:
            self.detail = f"holding at {distance:.0f} cm"
            motors.stop()
        elif error > 0:
            # Proportional approach, capped, so it eases in rather than
            # charging and overshooting.
            speed = min(config.KEEP_DISTANCE_MAX_SPEED,
                        config.KEEP_DISTANCE_MIN_SPEED + error * 1.1)
            if not cliff.sensor().safe_to_advance():
                motors.stop()
                self.detail = "cliff ahead"
                time.sleep(0.2)
                return
            self.detail = f"closing ({distance:.0f} cm)"
            motors.drive(speed, "mid")
        else:
            speed = min(config.KEEP_DISTANCE_MAX_SPEED,
                        config.KEEP_DISTANCE_MIN_SPEED + (-error) * 1.4)
            behind = gpio_devices.ranger().value("rear")
            if gpio_devices.ranger().rear is not None and (
                    behind is None or behind <= config.AVOID_REAR_STOP_CM):
                motors.stop()
                self.detail = "something behind"
                time.sleep(0.2)
                return
            self.detail = f"backing off ({distance:.0f} cm)"
            motors.drive(-speed, "mid")
        time.sleep(0.05)

    # -- camera stabilisation ---------------------------------------------
    def _step_steady(self) -> None:
        sensor = imu.imu()
        if not sensor.available:
            self.detail = "no MPU6050 fitted"
            self.start_mode("none")
            return
        controller = servos.controller()
        if self._steady_base is None:
            self._steady_base = controller.get_angle(config.CH_TILT)
            self.detail = "levelling"
        target = self._steady_base - sensor.pitch
        controller.move_to(config.CH_TILT, target, speed=200)
        self.detail = f"pitch {sensor.pitch:+.1f} deg"
        time.sleep(0.04)


_engine: BehaviourEngine | None = None
_lock = threading.Lock()


def engine() -> BehaviourEngine:
    global _engine
    with _lock:
        if _engine is None:
            item = BehaviourEngine()
            item.start()
            _engine = item
    return _engine
