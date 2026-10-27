"""
The robot as a single object: owns every subsystem, executes commands,
and publishes telemetry.

One dispatcher serves the web UI, the legacy WebSocket clients and the
infrared remote, so a command behaves identically no matter where it came
from. The original had three partial copies of this logic that had already
drifted apart.

Command names from the original protocol are preserved exactly, so the
Adeept desktop client and anything else you built against it keep working.
"""

from __future__ import annotations

import logging
import socket
import subprocess
import threading
import time

from . import behaviours, config, nightvision, wifi
from .mapping import recorder as map_recorder
from .hal import (adc, cliff, drive, encoders, gpio_devices, imu, ir, leds,
                  lidar, motors, odometry, pca9685, servos, steering)
from .vision import camera as camera_module

log = logging.getLogger(__name__)

try:
    import psutil
except ImportError:  # pragma: no cover
    psutil = None

SERVO_BY_NAME = {name: channel for channel, name in config.SERVO_NAMES.items()}


def local_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.settimeout(0.2)
            probe.connect(("8.8.8.8", 80))
            return probe.getsockname()[0]
    except OSError:
        try:
            return subprocess.check_output(["hostname", "-I"], text=True).split()[0]
        except Exception:
            return "127.0.0.1"


def cpu_temperature() -> float:
    try:
        with open("/sys/class/thermal/thermal_zone0/temp", encoding="utf-8") as handle:
            return round(int(handle.read().strip()) / 1000.0, 1)
    except OSError:
        return 0.0


def _cliff_reason(sensor) -> str:
    """Why forward is refused, in the order the operator should act on.

    The latch is listed before the sensor's own fault because it outlives
    the trip that set it: once the beam is back over floor there is no
    fault and nothing detected, and the old wording fell through to
    "cliff sensor unavailable" -- which points at the wiring when the real
    answer is that the robot has not backed away from the edge yet.
    """
    status = sensor.status()
    if sensor.detected:
        return "cliff ahead"
    if status["latched"]:
        return (f"cliff latch held -- reverse "
                f"{config.CLIFF_CLEAR_REVERSE_M * 100:.0f} cm or send cliffReset")
    return status["fault"] or "cliff sensor unavailable"


class Robot:
    def __init__(self) -> None:
        self.speed = config.DEFAULT_SPEED
        # direction: forward / backward / stop. steer: -1..1 of the usable
        # lock, positive left; 0 is straight ahead.
        self.drive_state = {"direction": "stop", "steer": 0.0}
        self.started_at = time.monotonic()
        self.last_command_at = time.monotonic()
        self.last_event = ""
        self._lock = threading.RLock()

        log.info("bringing up PCA9685 at 0x%02X", config.PCA9685_ADDRESS)
        pca9685.device()
        motors.stop()

        self.servos = servos.controller()
        self.leds = leds.strip()
        self.switches = gpio_devices.switches()
        self.buzzer = gpio_devices.buzzer()
        self.ultrasonic = gpio_devices.ultrasonic()
        self.rgb = gpio_devices.rgb_leds()
        self.imu = imu.imu()
        self.encoders = encoders.device()
        self.cliff = cliff.sensor()
        # Navigation sensing. Neither is in the safety loop: the guards in
        # motors.steer() never wait on the lidar or odometry.
        self.lidar = lidar.device()
        self.odometry = odometry.device()
        self.mapper = map_recorder.recorder()
        # Straight-line driving can go through the heading-hold loop; steered
        # driving does not, since a turn is a deliberate rotation and
        # regulating it to zero would cancel it.
        self.drive = drive.device()
        self.battery = adc.battery(on_low=self._on_low_battery)
        self.behaviours = behaviours.engine()
        self.camera = camera_module.service(on_motion=self._on_motion)
        self.night = nightvision.NightVision(self.camera)
        if self.night.lamp.available:
            self.night.start()
        self.ir = ir.receiver(on_key=self._on_ir_key)
        self.wifi = wifi.manager()

        self.leds.breathe(40, 70, 200)
        self._watchdog = threading.Thread(target=self._watchdog_loop, daemon=True)
        self._watchdog.start()
        self._cliff_guard = threading.Thread(target=self._cliff_guard_loop, daemon=True)
        self._cliff_guard.start()

    # -- event hooks -------------------------------------------------------
    def _on_low_battery(self, voltage: float) -> None:
        self.last_event = f"battery low: {voltage:.2f} V"
        log.warning(self.last_event)
        self.buzzer.alert()
        self.leds.solid(255, 40, 0)
        time.sleep(0.4)
        self.leds.breathe(40, 70, 200)

    def _on_motion(self, when) -> None:
        self.last_event = f"motion detected at {when:%H:%M:%S}"
        self.buzzer.beep()

    def _on_ir_key(self, action: str, pressed: bool) -> None:
        mapping = {
            "forward": ("forward", "DS"),
            "backward": ("backward", "DS"),
            "left": ("irLeft", "TS"),
            "right": ("irRight", "TS"),
        }
        if action in mapping:
            self.execute(mapping[action][0 if pressed else 1])
            return
        if not pressed:
            return
        singles = {
            "stop": "stop",
            "home": "home",
            "buzzer": "beep",
            "buzzer_tune": "song",
            "buzzer_alert": "alert",
            "buzzer_mute": "mute",
            "night_auto": "night_auto",
            "wifi_ap": "wifi_ap",
            "wifi_auto": "wifi_auto",
            "lights_toggle": "lights_toggle",
            "lights_breathe": "lights_breathe",
            "lights_police": "police",
            "lights_rainbow": "lights_rainbow",
            "lights_flow": "lights_flow",
            "lights_off": "lights_off",
            "speed_up": "speed_up",
            "speed_down": "speed_down",
        }
        if action == "night_toggle":
            self.night.set_manual(not self.night.lamp.on)
            return
        if action in singles:
            self.execute(singles[action])

    # -- safety ------------------------------------------------------------
    def _cliff_guard_loop(self) -> None:
        """Stop manual forward driving at an edge.

        Separate from the command watchdog, which ticks every 250 ms -- at
        88 cm/s that is 22 cm of travel, and the whole cliff budget is
        22.3 cm of beam minus an 8 cm brake slide. This runs at the same
        20 ms the behaviours use, so the reflex covers someone steering the
        car off a table, which is the likelier way it happens than any
        autonomous mode.
        """
        while True:
            time.sleep(config.CLIFF_GUARD_SECONDS)
            if not config.CLIFF_BLOCKS_MANUAL:
                continue
            if self.drive_state["direction"] != "forward":
                continue
            if self.cliff.safe_to_advance():
                continue
            with self._lock:
                if self.drive_state["direction"] != "forward":
                    continue
                self.drive_state["direction"] = "stop"
            self._apply_drive()
            reason = _cliff_reason(self.cliff)
            if self.last_event != reason:
                log.warning("stopping forward drive: %s", reason)
            self.last_event = reason

    def _watchdog_loop(self) -> None:
        """Stop and centre if a manual drive command stops being refreshed.

        The UI resends held buttons and keys every 500 ms, so 1.5 s of
        silence means the link or the browser has gone, not the driver.
        """
        while True:
            time.sleep(0.25)
            if self.behaviours.mode != "none" or self.camera.mode == "findlineCV":
                continue
            if self.drive_state["direction"] == "stop" and not self.drive_state["steer"]:
                continue
            if time.monotonic() - self.last_command_at > config.COMMAND_WATCHDOG_SECONDS:
                with self._lock:
                    self.drive_state = {"direction": "stop", "steer": 0.0}
                    self._apply_drive()
                self.last_event = "link timeout, motors stopped"

    def _apply_drive(self) -> None:
        direction = self.drive_state["direction"]
        fraction = self.drive_state["steer"]
        signed = {"forward": self.speed, "backward": -self.speed}.get(direction, 0)

        # Straight ahead with heading hold on: the loop owns the motors.
        if signed and not fraction and self.drive.enabled:
            self.drive.go(signed)
            return

        # Everything else has to release the loop first. Its thread writes
        # motors.steer() at DRIVE_UPDATE_HZ, so a stale target left running
        # would override the turn below twenty times a second. Releasing,
        # not stopping, so steering mid-drive does not brake for a tick.
        if self.drive.enabled:
            self.drive.release()
        # Steering is set even with no throttle, so the wheels can be
        # pointed before moving off; letting go of it centres them.
        motors.steer(signed, steering.angle_for_fraction(fraction))

    def _stop_autonomy(self) -> None:
        self.behaviours.stop()
        self.camera.set_mode("none")

    # -- command dispatch --------------------------------------------------
    def execute(self, command) -> dict:
        if isinstance(command, dict):
            return self._execute_structured(command)
        if not isinstance(command, str):
            return {"status": "error", "message": "unsupported command type"}

        command = command.strip()
        if not command:
            return {"status": "error", "message": "empty command"}

        self.last_command_at = time.monotonic()
        head = command.split()[0]
        argument = command[len(head):].strip()

        with self._lock:
            handler = _EXACT.get(command)
            if handler:
                return handler(self) or {"status": "ok"}
            handler = _PREFIX.get(head)
            if handler:
                return handler(self, argument) or {"status": "ok"}
            # legacy forms with the value glued on, e.g. "SiLeft2"
            for prefix, legacy in _GLUED.items():
                if command.startswith(prefix) and command[len(prefix):].strip().isdigit():
                    return legacy(self, command[len(prefix):].strip()) or {"status": "ok"}
        return {"status": "error", "message": f"unknown command: {command}"}

    def _execute_structured(self, payload: dict) -> dict:
        title = payload.get("title") or payload.get("type")
        data = payload.get("data")
        if title == "findColorSet" and isinstance(data, (list, tuple)) and len(data) >= 3:
            self.camera.set_color_target(int(data[0]), int(data[1]), int(data[2]))
            return {"status": "ok", "title": "findColorSet"}
        if title == "trackSelect" and isinstance(data, dict):
            self.camera.set_mode("trackObject")
            self.camera.select_target(float(data.get("x", 0.5)), float(data.get("y", 0.5)))
            return {"status": "ok"}
        if title == "servo" and isinstance(data, dict):
            channel = SERVO_BY_NAME.get(str(data.get("name")))
            if channel is None:
                return {"status": "error", "message": "unknown servo"}
            self.servos.move_to(channel, float(data.get("angle", 90)))
            return {"status": "ok"}
        if title == "drive" and isinstance(data, dict):
            # {"speed": -100..100, "steer": -1..1}, for scripted clients.
            self.last_command_at = time.monotonic()
            motors.steer(float(data.get("speed", 0)),
                         steering.angle_for_fraction(float(data.get("steer", 0))))
            return {"status": "ok"}
        if title == "leds" and isinstance(data, dict):
            self.leds.solid(int(data.get("r", 0)), int(data.get("g", 0)), int(data.get("b", 0)))
            return {"status": "ok"}
        return {"status": "error", "message": f"unknown payload: {title}"}

    # -- telemetry ---------------------------------------------------------
    def telemetry(self) -> dict:
        distance = self.behaviours.distance_cm
        if distance is None:
            distance = self.ultrasonic.distance_cm()
        return {
            "uptime": round(time.monotonic() - self.started_at, 1),
            "ip": local_ip(),
            "speed": self.speed,
            "drive": dict(self.drive_state),
            "motors": {"left": motors.current()[0], "right": motors.current()[1],
                       "steer_deg": round(motors.current_angle(), 1),
                       "refused": motors.blocked_reason()},
            "battery": self.battery.status(),
            "distance": distance,
            "mode": self.behaviours.mode if self.behaviours.mode != "none" else self.camera.mode,
            "behaviour": self.behaviours.status(),
            "ranger": gpio_devices.ranger().status(),
            "camera": self.camera.status(),
            "servos": self.servos.angles(),
            "servo_home": self.servos.home_angles(),
            "leds": self.leds.status(),
            "switches": self.switches.status(),
            "imu": self.imu.status(),
            "encoders": self.encoders.snapshot(),
            "cliff": self.cliff.status(),
            "lidar": self.lidar.status(),
            "odometry": self.odometry.status(),
            "mapping": self.mapper.status(),
            "drive_loop": self.drive.status(),
            "steering": steering.calibration(),
            "ir": self.ir.status(),
            "night": self.night.status(),
            "wifi": self.wifi.status(),
            "cpu_temp": cpu_temperature(),
            "cpu": psutil.cpu_percent() if psutil else 0.0,
            "ram": psutil.virtual_memory().percent if psutil else 0.0,
            "last_event": self.last_event,
        }

    def shutdown(self) -> None:
        log.info("shutting down")
        try:
            self.behaviours.shutdown()
            self.camera.shutdown()
            self.servos.shutdown()
            self.battery.shutdown()
            self.imu.shutdown()
            drive.shutdown()
            encoders.shutdown()
            cliff.shutdown()
            self.mapper.stop()
            lidar.shutdown()
            odometry.shutdown()
            self.ir.shutdown()
            self.night.shutdown()
            self.wifi.shutdown()
            self.buzzer.stop()
            self.switches.all_off()
            self.leds.shutdown()
            motors.shutdown()
            pca9685.device().all_off()
        except Exception as exc:
            log.debug("shutdown error: %s", exc)


# ---------------------------------------------------------------------------
# Handlers
# ---------------------------------------------------------------------------
def _drive(direction: str | None = None, steer: float | None = None):
    def handler(robot: Robot):
        # A forward command is REFUSED at an edge, not accepted and then
        # cancelled. The guard thread ticks every 20 ms, so an accepted
        # command buys ~1.8 cm of travel before being undone -- and pressing
        # forward repeatedly ratchets the robot over the edge a bruise at a
        # time. Refusing here means the press does nothing at all.
        if direction == "forward" and not robot.cliff.safe_to_advance():
            reason = _cliff_reason(robot.cliff)
            robot.last_event = f"forward refused: {reason}"
            robot.drive_state["direction"] = "stop"
            robot._apply_drive()
            return
        if direction is not None:
            robot.drive_state["direction"] = direction
        if steer is not None:
            robot.drive_state["steer"] = steer
        robot._apply_drive()
    return handler


def _steer(robot: Robot, argument: str):
    """steer <-1..1>: fraction of the usable lock, positive left. The UI's
    steering control sends this continuously while it is held."""
    try:
        fraction = max(-1.0, min(1.0, float(argument)))
    except ValueError:
        return {"status": "error", "message": "steer takes -1..1"}
    robot.drive_state["steer"] = fraction
    robot._apply_drive()
    return {"status": "ok", "steer": fraction}


def _jog(channel: int, direction: int):
    def handler(robot: Robot):
        robot.servos.jog(channel, direction)
    return handler


def _jog_stop(channel: int):
    def handler(robot: Robot):
        robot.servos.stop_jog(channel)
    return handler


def _switch(port: int, on: bool):
    def handler(robot: Robot):
        if not robot.switches.set(port, on):
            reason = robot.switches.blocked.get(port, "port unavailable")
            return {"status": "error", "message": reason}
    return handler


def _behaviour(mode: str):
    def handler(robot: Robot):
        robot.camera.set_mode("none")
        robot.behaviours.start_mode(mode)
    return handler


def _track_centre(robot: "Robot"):
    """Switch to tracking and lock the centre of frame in one step."""
    robot.behaviours.stop()
    robot.camera.set_mode("trackObject")
    robot.camera.select_centre()
    return {"status": "ok"}


def _cv_mode(mode: str):
    def handler(robot: Robot):
        robot.behaviours.stop()
        robot.camera.set_mode(mode)
    return handler


def _steer_cal(robot: Robot, argument: str):
    """steerCal <center|left|right> <pulse us>: live calibration from the
    UI's sliders. Points the wheels at that pulse so it can be judged."""
    parts = argument.split()
    try:
        which, pulse = parts[0], float(parts[1])
    except (IndexError, ValueError):
        return {"status": "error", "message": "usage: steerCal <center|left|right> <us>"}
    # Stop first: a lock preview mid-drive would swerve the car.
    if robot.drive_state["direction"] != "stop":
        robot.drive_state["direction"] = "stop"
        if robot.drive.enabled:
            robot.drive.release()
        motors.steer(0, motors.current_angle())
    robot.drive_state["steer"] = 0.0
    error = steering.calibrate(which, pulse)
    if error:
        return {"status": "error", "message": error}
    return {"status": "ok", "steering": steering.calibration()}


def _steer_cal_revert(robot: Robot):
    """Throw away unsaved slider changes: back to the saved pulses."""
    config.load_calibration()
    robot.drive_state["steer"] = 0.0
    robot._apply_drive()
    return {"status": "ok", "steering": steering.calibration()}


def _stop_all(robot: Robot):
    robot.drive_state = {"direction": "stop", "steer": 0.0}
    robot._stop_autonomy()
    robot.servos.stop_all_jogs()
    robot._apply_drive()


def _home(robot: Robot):
    robot.servos.go_home()


def _lights_toggle(robot: Robot):
    if robot.leds.mode == "off":
        robot.leds.breathe(40, 70, 200)
    else:
        robot.leds.off()


def _speed_change(delta: int):
    def handler(robot: Robot):
        robot.speed = max(10, min(100, robot.speed + delta))
        robot._apply_drive()
        return {"status": "ok", "speed": robot.speed}
    return handler


def _set_speed(robot: Robot, argument: str):
    try:
        robot.speed = max(0, min(100, int(float(argument))))
    except ValueError:
        return {"status": "error", "message": "speed must be a number"}
    robot._apply_drive()
    return {"status": "ok", "speed": robot.speed}


def _servo_absolute(robot: Robot, argument: str):
    parts = argument.split()
    if len(parts) != 2:
        return {"status": "error", "message": "usage: servo <name> <angle>"}
    channel = SERVO_BY_NAME.get(parts[0])
    if channel is None:
        return {"status": "error", "message": f"unknown servo '{parts[0]}'"}
    try:
        robot.servos.move_to(channel, float(parts[1]))
    except ValueError:
        return {"status": "error", "message": "angle must be a number"}
    return {"status": "ok"}


def _trim(robot: Robot, argument: str, delta: float):
    try:
        channel = int(argument)
    except ValueError:
        channel = SERVO_BY_NAME.get(argument, -1)
    if channel not in config.SERVO_NAMES:
        return {"status": "error", "message": "unknown servo"}
    value = robot.servos.nudge_home(channel, delta)
    return {"status": "ok", "channel": channel, "home": value}


def _save_trim(robot: Robot, argument: str = ""):
    robot.servos.save_calibration()
    robot.servos.go_home()
    return {"status": "ok", "saved": robot.servos.home_angles()}


def _reset_trim(robot: Robot):
    robot.servos.reset_calibration()
    return {"status": "ok", "home": robot.servos.home_angles()}


def _lights_solid(robot: Robot, argument: str):
    parts = argument.split()
    if len(parts) != 3:
        return {"status": "error", "message": "usage: lights_solid <r> <g> <b>"}
    robot.leds.solid(*(int(p) for p in parts))
    return {"status": "ok"}


def _brightness(robot: Robot, argument: str):
    try:
        robot.leds.set_brightness(int(argument))
    except ValueError:
        return {"status": "error", "message": "brightness must be 0-255"}
    return {"status": "ok"}


def _cv_number(setter):
    def handler(robot: Robot, argument: str):
        try:
            value = int(float(argument))
        except ValueError:
            return {"status": "error", "message": "expected a number"}
        setter(robot, value)
        return {"status": "ok"}
    return handler


def _info(robot: Robot):
    return {"status": "ok", "title": "get_info", "data": robot.telemetry()}


def _scan(robot: Robot):
    from .hal import i2c
    return {"status": "ok", "devices": [f"0x{a:02X}" for a in i2c.scan()]}


_EXACT = {
    # driving
    "forward": _drive(direction="forward"),
    "backward": _drive(direction="backward"),
    "DS": _drive(direction="stop"),
    "left": _drive(steer=1.0),          # full usable lock while held
    "right": _drive(steer=-1.0),
    "TS": _drive(steer=0.0),            # turn stop: wheels straight
    "irLeft": _drive(steer=config.IR_STEER_FRACTION),
    "irRight": _drive(steer=-config.IR_STEER_FRACTION),
    "steerCalSave": lambda r: {"status": "ok", "saved": steering.save_calibration()},
    "steerCalRevert": _steer_cal_revert,
    "stop": _stop_all,
    "coast": lambda r: motors.coast(),
    # Release the cliff latch by hand -- for when the robot has been lifted
    # and moved, so the encoders never saw it back away from the edge.
    "cliffReset": lambda r: r.cliff.reset(),
    # Mapping run (task T-012): record while driving from the web UI.
    "mapRecordStart": lambda r: r.mapper.start(),
    "mapRecordStop": lambda r: r.mapper.stop(),
    "odomReset": lambda r: r.odometry.reset(),
    "speed_up": _speed_change(+10),
    "speed_down": _speed_change(-10),

    # camera gimbal (original names)
    "lookleft": _jog(config.CH_PAN, -1),
    "lookright": _jog(config.CH_PAN, +1),
    "LRstop": _jog_stop(config.CH_PAN),
    "up": _jog(config.CH_TILT, -1),
    "down": _jog(config.CH_TILT, +1),
    "UDstop": _jog_stop(config.CH_TILT),
    "home": _home,

    # switch ports
    "Switch_1_on": _switch(1, True), "Switch_1_off": _switch(1, False),
    "Switch_2_on": _switch(2, True), "Switch_2_off": _switch(2, False),
    "Switch_3_on": _switch(3, True), "Switch_3_off": _switch(3, False),

    # behaviours (original names kept, clearer aliases added)
    "automatic": _behaviour("avoid"),
    "automaticOff": lambda r: r.behaviours.stop(),
    "avoid": _behaviour("avoid"),
    "KD": _behaviour("keepDistance"),
    "keepDistance": _behaviour("keepDistance"),
    "keepDistanceOff": lambda r: r.behaviours.stop(),
    "steadyCamera": _behaviour("steady"),
    "steadyCameraOff": lambda r: r.behaviours.stop(),

    # vision
    "findColor": _cv_mode("findColor"),
    "motionGet": _cv_mode("watchDog"),
    "CVFL": _cv_mode("findlineCV"),
    "trackObject": _cv_mode("trackObject"),
    "trackClear": lambda r: r.camera.clear_target(),
    "trackCentre": _track_centre,
    "trackCenter": _track_centre,
    "trackFollowOn": lambda r: setattr(r.camera, "track_follow", True),
    "trackFollowOff": lambda r: setattr(r.camera, "track_follow", False),
    "stopCV": lambda r: _stop_all(r),
    "cvDriveOn": lambda r: setattr(r.camera, "cv_drive", True),
    "cvDriveOff": lambda r: (setattr(r.camera, "cv_drive", False), motors.stop()),

    # lights
    "police": lambda r: r.leds.police(),
    "policeOff": lambda r: r.leds.breathe(40, 70, 200),
    "lights_off": lambda r: r.leds.off(),
    "lights_breathe": lambda r: r.leds.breathe(40, 70, 200),
    "lights_rainbow": lambda r: r.leds.rainbow(),
    "lights_flow": lambda r: r.leds.flowing(),
    "lights_toggle": _lights_toggle,

    # buzzer
    "beep": lambda r: r.buzzer.beep(),
    "alert": lambda r: r.buzzer.alert(),
    "song": lambda r: r.buzzer.song(),
    "mute": lambda r: r.buzzer.stop(),

    # calibration and info
    "PWMINIT": _home,
    "PWMD": _reset_trim,
    "trim_save": _save_trim,
    "trim_reset": _reset_trim,
    "get_info": _info,
    "i2c_scan": _scan,
    "imu_calibrate": lambda r: r.imu.calibrate(),

    # night vision
    "night_on": lambda r: r.night.set_manual(True),
    "night_off": lambda r: r.night.set_manual(False),
    "night_auto": lambda r: r.night.set_auto(True),
    "night_manual": lambda r: r.night.set_auto(False),

    # wifi mode -- bindable to the remote so it works with no network at all
    "wifi_ap": lambda r: r.wifi.set_mode("ap"),
    "wifi_auto": lambda r: r.wifi.set_mode("auto"),
    "wifi_client": lambda r: r.wifi.set_mode("client"),
}

_PREFIX = {
    "wsB": _set_speed,
    "speed": _set_speed,
    "steer": _steer,
    "steerCal": _steer_cal,
    "servo": _servo_absolute,
    "SiLeft": lambda r, a: _trim(r, a, -1.0),
    "SiRight": lambda r, a: _trim(r, a, +1.0),
    "PWMMS": _save_trim,
    "lights_solid": _lights_solid,
    "brightness": _brightness,
    "CVFLColorSet": _cv_number(lambda r, v: setattr(r.camera, "line_color", 255 if v else 0)),
    "CVFLL1": _cv_number(lambda r, v: setattr(r.camera, "line_row_1", v)),
    "CVFLL2": _cv_number(lambda r, v: setattr(r.camera, "line_row_2", v)),
    "CVFLSP": _cv_number(lambda r, v: setattr(r.camera, "line_threshold", v)),
    "threshold": _cv_number(lambda r, v: setattr(r.camera, "line_threshold", v)),
}

# The Adeept clients send "SiLeft2" with no space; accept both spellings.
_GLUED = {
    "SiLeft": lambda r, a: _trim(r, a, -1.0),
    "SiRight": lambda r, a: _trim(r, a, +1.0),
    "PWMMS": _save_trim,
    "wsB": _set_speed,
}


_robot: Robot | None = None
_lock = threading.Lock()


def robot() -> Robot:
    global _robot
    with _lock:
        if _robot is None:
            _robot = Robot()
    return _robot
