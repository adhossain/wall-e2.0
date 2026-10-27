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
from .hal import cliff, gpio_devices, imu, motors, servos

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
    def _back_off(self, speed: float, seconds: float) -> bool:
        """Reverse for a while, watching the rear sensor.

        The behaviours used to back up blind, which is what the rear HC-SR04
        was fitted for. Returns False if something is close behind, or if
        the rear sensor is fitted but not trustworthy -- an unhealthy sensor
        reports open space, so believing it means reversing into whatever is
        actually there.
        """
        ranger = gpio_devices.ranger()
        motors.drive(-abs(speed), "mid")
        deadline = time.time() + seconds
        while time.time() < deadline:
            if ranger.rear is not None:
                behind = ranger.value("rear")
                if behind is None or behind <= config.AVOID_REAR_STOP_CM:
                    motors.stop()
                    self.detail = ("something behind" if behind is not None
                                   else "rear sensor unavailable")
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

    def _look_around(self) -> tuple[float, float]:
        """Pivot each way and measure, returning (left_cm, right_cm)."""
        ranger = gpio_devices.ranger()
        motors.drive(config.AVOID_TURN_SPEED, "spinleft")
        time.sleep(config.AVOID_LOOK_TIME_S)
        motors.stop()
        time.sleep(0.25)                     # let the readings settle
        left = ranger.value() or 0.0

        motors.drive(config.AVOID_TURN_SPEED, "spinright")
        time.sleep(config.AVOID_LOOK_TIME_S * 2)
        motors.stop()
        time.sleep(0.25)
        right = ranger.value() or 0.0
        return left, right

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

        # Something is in the way: look both ways and take the roomier side.
        motors.stop()
        self.detail = "looking for a gap"
        left, right = self._look_around()

        if left > right:
            self.detail = f"turning left ({left:.0f} vs {right:.0f} cm)"
            motors.drive(config.AVOID_TURN_SPEED, "spinleft")
            time.sleep(config.AVOID_LOOK_TIME_S * 2)
        else:
            self.detail = f"turning right ({right:.0f} vs {left:.0f} cm)"
        motors.stop()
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
