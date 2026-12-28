"""
The web console's view of the robot: the old firmware's Robot class, as a
ROS node.

One dispatcher serves the browser, the legacy :8888 WebSocket clients and
the IR remote, so a command behaves identically wherever it came from.
Command names from the original Adeept protocol are kept exactly; each one
now becomes a ROS message, service call or parameter change instead of a
direct hardware call.

Driving: the bridge holds the manual drive state (direction, steering
fraction, speed) and republishes it on /cmd_drive at 10 Hz while the driver
is holding a control. The browser resends held controls every 500 ms; if it
goes quiet for 1.5 s the bridge stops and centres ("link timeout"). If the
bridge itself dies, the base node's 0.5 s watchdog stops the car.

Telemetry: every node publishes a JSON status; this merges them into the
exact dict the old UI reads, so index.html, simple.html and lidar.html are
served unchanged (bar the mapping download link).
"""

from __future__ import annotations

import glob
import json
import math
import queue
import socket
import subprocess
import threading
import time

from rcl_interfaces.msg import Parameter as ParameterMsg
from rcl_interfaces.msg import ParameterType, ParameterValue, SetParametersResult
from rcl_interfaces.srv import SetParameters
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, CompressedImage, Imu, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from walle_hardware.node_util import (LATCHED, POWER_REQUEST, POWER_TOPIC, SENSOR, dumps,
                                      slow_when_asleep,
                                      watch_static_yaw)
from walle_interfaces.msg import DriveCommand, GimbalCommand

from . import config, mapping, profiler, wifi
from .audio import link as audio_link
from .claude_mode import ClaudeMode
from .listener import WakeListener
from .skills import NO_EVENTS, SkillsMixin

try:
    import psutil
except ImportError:  # pragma: no cover
    psutil = None

STATUS_NODES = ("husky_track", "base", "imu", "power", "sonar", "esp32", "gimbal", "lidar", "leds", "buzzer",
                "ir_remote", "oled", "behaviours", "vision", "scan_filter")
STATUS_STALE_S = 5.0
# camera_ros FrameDurationLimits tops out at 1040311 us: about one frame a
# second, the nearest it gets to "off" without stopping its service.
CAMERA_SLOWEST_FPS = 1_000_000 / 1_040_311
SERVO_AXES = {"pan": "pan", "tilt": "tilt"}
NAN = float("nan")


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


def fan_state() -> dict:
    """The heatsink fan, switched by the kernel's gpio-fan overlay (GPIO26,
    on at 60 C). It shows up as a thermal cooling device; none = not set up."""
    for device in glob.glob("/sys/class/thermal/cooling_device*"):
        try:
            with open(f"{device}/type", encoding="utf-8") as handle:
                if "fan" not in handle.read():
                    continue
            with open(f"{device}/cur_state", encoding="utf-8") as handle:
                return {"available": True, "on": int(handle.read().strip()) > 0}
        except (OSError, ValueError):
            continue
    return {"available": False, "on": None}


def _param(name: str, value) -> ParameterMsg:
    if isinstance(value, (list, tuple)):
        v = ParameterValue(type=ParameterType.PARAMETER_INTEGER_ARRAY,
                           integer_array_value=[int(x) for x in value])
    elif isinstance(value, bool):
        v = ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
    elif isinstance(value, int):
        v = ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=value)
    elif isinstance(value, float):
        v = ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=value)
    else:
        v = ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(value))
    return ParameterMsg(name=name, value=v)


class OnDemand:
    """A subscription that exists only while something is using it.

    Every message costs the Python executor about a millisecond however
    little the callback does, and the camera (30/s) and lidar (10/s) were
    most of the bridge's CPU while nobody was looking at either. Users call
    touch(); the slow tick drops the subscription after idle_s without one.
    """

    def __init__(self, node: Node, msg_type, topic: str, callback, qos, idle_s: float) -> None:
        self.node, self.args, self.idle_s = node, (msg_type, topic, callback, qos), idle_s
        self.sub = None
        self.last = 0.0
        self.since = 0.0
        self._lock = threading.Lock()

    def touch(self) -> None:
        self.last = time.monotonic()
        with self._lock:
            if self.sub is None:
                self.sub = self.node.create_subscription(*self.args, event_callbacks=NO_EVENTS)
                self.since = self.last

    @property
    def active(self) -> bool:
        return self.sub is not None

    def expire(self) -> None:
        with self._lock:
            if self.sub is not None and time.monotonic() - self.last > self.idle_s:
                self.node.destroy_subscription(self.sub)
                self.sub = None


class Bridge(SkillsMixin, Node):
    def __init__(self) -> None:
        super().__init__("web")
        for name, attribute in config.PARAMETERS.items():
            self.declare_parameter(name, getattr(config, attribute))
            setattr(config, attribute, self.get_parameter(name).value)
        # Live changes apply at once (e.g. power.idle_timeout_s 0 while
        # calibrating, so the robot does not doze off mid-measurement).
        self.add_on_set_parameters_callback(self._on_params)

        self.speed = int(config.DEFAULT_SPEED)
        self.drive_state = {"direction": "stop", "steer": 0.0}
        self.manual_active = False
        self.started_at = time.monotonic()
        self.last_command_at = time.monotonic()
        self.last_event = ""
        self._low_warned_at = 0.0
        self._lock = threading.RLock()
        self._command_seq: dict[str, int] = {}     # page id -> newest held-control number done

        self.statuses: dict[str, tuple[dict, float]] = {}
        self.scan: LaserScan | None = None
        self.scan_at = 0.0
        self.laser_yaw: dict[str, float] = {}
        watch_static_yaw(self, "base_link",
                         lambda frame, yaw: self.laser_yaw.__setitem__(frame, yaw))
        self.imu_tilt = (0.0, 0.0)
        # Latest JPEG from each stream. With no camera mode running the
        # console shows camera_ros's own JPEG (encoded in C++, full rate);
        # with one running, the vision node's frames with their overlays.
        self._frames: dict[str, bytes | None] = {"camera": None, "vision": None}
        self._camera_stamps: list[float] = []
        self.frame_condition = threading.Condition()

        self.drive_pub = self.create_publisher(DriveCommand, "/cmd_drive", 10)
        self.behaviour_pub = self.create_publisher(String, "/behaviour/mode", 10)
        self.vision_pub = self.create_publisher(String, "/vision/command", 10)
        self.gimbal_pub = self.create_publisher(GimbalCommand, "/gimbal/cmd", 10)
        self.leds_pub = self.create_publisher(String, "/leds/command", 10)
        self.buzzer_pub = self.create_publisher(String, "/buzzer/command", 10)
        self.ui_state_pub = self.create_publisher(String, "/walle/ui_state", LATCHED)
        self.gimbal_limit_pub = self.create_publisher(String, "/gimbal/limit", 10)
        self.husky_pub = self.create_publisher(String, "/huskylens/command", 10)
        self.husky_track_pub = self.create_publisher(String, "/husky_track/command", 10)
        self.husky: dict | None = None
        self.husky_at = 0.0
        self.create_subscription(String, "/huskylens/results", self._on_husky, 10)

        for name in STATUS_NODES:
            self.create_subscription(String, f"/{name}/status",
                                     lambda m, n=name: self._on_status(n, m), LATCHED)
        # The front distance comes from the sonar node's status; the lidar
        # and the camera only flow while something uses them (OnDemand).
        self.scan_sub = OnDemand(self, LaserScan, "/scan", self._on_scan, SENSOR, 10.0)
        self.imu_sub = None          # only while recording a map (tilt count)
        self.create_subscription(BatteryState, "/battery", self._on_battery, 10)
        latest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.video_subs = [
            OnDemand(self, CompressedImage, "/vision/image/compressed",
                     lambda m: self._on_frame("vision", m), latest, 5.0),
            OnDemand(self, CompressedImage, "/camera/image_raw/compressed",
                     lambda m: self._on_frame("camera", m), latest, 5.0),
        ]
        self._ir_queue: queue.Queue[str] = queue.Queue()
        threading.Thread(target=self._ir_worker, name="ir-keys", daemon=True).start()
        self.create_subscription(String, "/ir/key", self._on_ir_key, 10)
        self.create_subscription(String, "/vision/motion", self._on_motion, 10)

        self._service_clients: dict[str, object] = {}
        self._client_group = ReentrantCallbackGroup()
        self.wifi = wifi.manager()
        self.claude = ClaudeMode()
        self._init_skills()
        self.speaking_until = 0.0           # the wake listener is deaf while WALL-E talks
        self.listener = WakeListener(self)
        self.listener.start()
        self.recorder = mapping.BagRecorder(self)

        # -- power: sleep when idle, wake on any command ------------------
        self.sleeping = False
        self.awake_since = 0.0
        self.last_activity = time.monotonic()
        self.power_error = ""
        self._camera_reasserted = 0.0
        self._camera_job_lock = threading.Lock()
        self._camera_job_running = False
        self._camera_job_next = None
        current = self._read_cpufreq("scaling_governor")
        # A restart while asleep would otherwise adopt the sleep governor as
        # the awake one and leave the CPU slow for good.
        self.awake_governor = config.AWAKE_GOVERNOR or (
            "ondemand" if current in ("", config.SLEEP_GOVERNOR) else current)
        self._set_governor(self.awake_governor)
        self.power_pub = self.create_publisher(String, POWER_TOPIC, LATCHED)
        self.power_pub.publish(String(data="awake"))
        self.create_subscription(String, POWER_REQUEST,
                                 lambda m: self.wake(m.data or "request"), 10)
        # Asleep there is no manual driving (sleep() stops it, any command wakes):
        # 1 Hz is plenty, and 10 wake-ups a second at 600 MHz were not free.
        slow_when_asleep(self, self.create_timer(0.1, self._drive_tick), 1.0)
        self.create_timer(1.0, self._slow_tick)

    def _on_params(self, params) -> SetParametersResult:
        for param in params:
            attribute = config.PARAMETERS.get(param.name)
            if attribute:
                setattr(config, attribute, param.value)
        return SetParametersResult(successful=True)

    # ======================================================================
    # ROS plumbing
    # ======================================================================
    def _client(self, kind, name: str):
        # Clients live in their own reentrant group: a reply must be
        # processable while a timer or subscription callback is running,
        # or a Flask thread waiting on it would stall until the timeout.
        if name not in self._service_clients:
            self._service_clients[name] = self.create_client(kind, name,
                                                     callback_group=self._client_group)
        return self._service_clients[name]

    def _call(self, kind, name: str, request, timeout: float = 3.0):
        """Blocking call from a Flask thread; the executor spins elsewhere."""
        client = self._client(kind, name)
        if not client.wait_for_service(timeout_sec=0.5):
            return None, f"{name} not available -- is that node running?"
        future = client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(timeout):
            return None, f"{name} timed out"
        return future.result(), ""

    def call_trigger(self, name: str) -> dict:
        result, error = self._call(Trigger, name, Trigger.Request())
        if result is None:
            return {"status": "error", "message": error}
        return {"status": "ok" if result.success else "error", "message": result.message}

    def set_params(self, node: str, values: dict) -> str:
        """Set parameters on another node; '' on success, else why not."""
        request = SetParameters.Request(parameters=[_param(k, v) for k, v in values.items()])
        result, error = self._call(SetParameters, f"/{node}/set_parameters", request)
        if result is None:
            return error
        reasons = [r.reason for r in result.results if not r.successful]
        return "; ".join(reasons)

    def _say(self, publisher, text: str) -> None:
        publisher.publish(String(data=text))

    def leds(self, text: str) -> None:
        self._say(self.leds_pub, text)

    def buzzer(self, text: str) -> None:
        self._say(self.buzzer_pub, text)

    def vision(self, text: str) -> None:
        self._say(self.vision_pub, text)

    def behaviour(self, mode: str) -> None:
        self._say(self.behaviour_pub, mode)

    def gimbal(self, mode: int, pan: float = NAN, tilt: float = NAN, speed: float = 0.0) -> None:
        # A hand on the gimbal wins: HuskyLens tracking holds still until it's let go.
        self.husky_track_pub.publish(String(data="pause"))
        self.gimbal_pub.publish(GimbalCommand(mode=mode, pan=float(pan), tilt=float(tilt),
                                              speed=float(speed)))

    # -- caches ------------------------------------------------------------
    def _on_status(self, name: str, msg: String) -> None:
        try:
            self.statuses[name] = (json.loads(msg.data), time.monotonic())
        except ValueError:
            pass

    def node_status(self, name: str) -> dict:
        """A node's latest status, or {} if it is not running."""
        data, received = self.statuses.get(name, ({}, 0.0))
        return data if time.monotonic() - received < STATUS_STALE_S else {}

    def _on_scan(self, msg: LaserScan) -> None:
        self.scan = msg
        self.scan_at = time.monotonic()
        pitch, roll = self.imu_tilt
        self.recorder.note_scan(max(abs(pitch), abs(roll)) > config.MAP_TILT_LIMIT_DEG)

    def _on_husky(self, msg: String) -> None:
        try:
            self.husky, self.husky_at = json.loads(msg.data), time.monotonic()
        except ValueError:
            pass

    def husky_view(self) -> dict:
        """The latest HuskyLens results for the console's overlay (polled ~8 Hz)."""
        if self.husky is None:
            return {"available": False, "error": "no results from the HuskyLens yet"}
        age = time.monotonic() - self.husky_at
        view = dict(self.husky)
        view["available"] = age < 1.5
        view["error"] = "" if age < 1.5 else f"no results for {age:.0f} s"
        if age >= 1.5:
            view["objects"] = []
        view["track"] = self.node_status("husky_track") or {"state": "off", "target": None}
        return view

    def _on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x)))))
        self.imu_tilt = (pitch, roll)

    def _stream(self) -> str:
        camera_mode = self.node_status("vision").get("camera", {}).get("mode", "none")
        return "camera" if camera_mode == "none" else "vision"

    @property
    def frame(self) -> bytes | None:
        """The frame the console should show right now."""
        return self._frames[self._stream()] or self._frames["camera"]

    def watch_video(self) -> None:
        """Someone wants frames: keep the camera (and overlay) streams flowing."""
        for sub in self.video_subs:
            sub.touch()

    def fresh_frame(self, timeout: float = 3.0) -> bytes | None:
        """The current frame, waiting for one if the stream was idle."""
        was_active = self.video_subs[1].active
        self.watch_video()
        if was_active and self.frame is not None:
            return self.frame
        with self.frame_condition:
            old, deadline = self.frame, time.monotonic() + timeout
            while self.frame is old and time.monotonic() < deadline:
                self.frame_condition.wait(timeout=0.3)
        return self.frame

    def camera_fps(self) -> float:
        stamps = self._camera_stamps
        if len(stamps) < 2 or time.monotonic() - stamps[-1] > 2.0:
            return 0.0
        return round((len(stamps) - 1) / (stamps[-1] - stamps[0]), 1)

    def _on_frame(self, source: str, msg: CompressedImage) -> None:
        if self.sleeping and config.PAUSE_CAMERA:
            return                  # camera paused: relay nothing, keep the last frame
        if source == "camera":
            self._camera_stamps.append(time.monotonic())
            if len(self._camera_stamps) > 30:
                self._camera_stamps.pop(0)
        if source != self._stream() and self._frames[source] is not None:
            self._frames[source] = bytes(msg.data)       # keep it fresh, wake no one
            return
        with self.frame_condition:
            self._frames[source] = bytes(msg.data)
            self.frame_condition.notify_all()

    def _on_battery(self, msg: BatteryState) -> None:
        now = time.monotonic()
        if (msg.power_supply_health == BatteryState.POWER_SUPPLY_HEALTH_DEAD
                and now - self._low_warned_at > 60):
            self._low_warned_at = now
            self.last_event = f"battery low: {msg.voltage:.2f} V"
            self.get_logger().warning(self.last_event)
            self.buzzer("alert")
            self.leds("flash 255 40 0 0.4")
            if config.LOW_BATTERY_SPEECH:
                threading.Thread(target=self._say_low_battery, daemon=True,
                                 name="low-battery-speech").start()

    def _say_low_battery(self) -> None:
        """The spoken warning, after the alert tone (both on the speaker)."""
        time.sleep(0.6)                         # let the tone finish first
        try:
            audio_link().speak(config.LOW_BATTERY_SPEECH, "en")
        except Exception as exc:                # no sound card, no voice: the tone is enough
            self.get_logger().warning(f"low battery speech failed: {exc}")

    def _on_motion(self, msg: String) -> None:
        self.last_event = f"motion detected at {msg.data}"
        self.buzzer("beep")

    def _on_ir_key(self, msg: String) -> None:
        # Commands run on their own thread, in order: some block (a service call,
        # nmcli), and the executor is single-threaded -- a blocking call here
        # would stall every other callback, or wait forever on its own reply.
        self._ir_queue.put(msg.data)

    def _ir_worker(self) -> None:
        while True:
            data = self._ir_queue.get()
            try:
                self._handle_ir_key(data)
            except Exception as exc:          # noqa: BLE001 -- keep the remote working
                self.get_logger().warning(f"IR key failed: {exc!r}")

    def _handle_ir_key(self, data: str) -> None:
        try:
            key = json.loads(data)
        except ValueError:
            return
        action, pressed = key.get("action", ""), bool(key.get("pressed"))
        momentary = {"forward": ("forward", "DS"), "backward": ("backward", "DS"),
                     "left": ("irLeft", "TS"), "right": ("irRight", "TS")}
        if action in momentary:
            self.execute(momentary[action][0 if pressed else 1])
            return
        if not pressed:
            return
        if action == "night_toggle":
            self.vision("night toggle")
            return
        singles = {"stop": "stop", "home": "home", "buzzer": "beep", "buzzer_tune": "song",
                   "buzzer_alert": "alert", "buzzer_mute": "mute", "night_auto": "night_auto",
                   "wifi_ap": "wifi_ap", "wifi_auto": "wifi_auto",
                   "lights_toggle": "lights_toggle", "lights_breathe": "lights_breathe",
                   "lights_police": "police", "lights_rainbow": "lights_rainbow",
                   "lights_flow": "lights_flow", "lights_off": "lights_off",
                   "speed_up": "speed_up", "speed_down": "speed_down"}
        if action in singles:
            self.execute(singles[action])

    # ======================================================================
    # Driving
    # ======================================================================
    def cliff_safe(self) -> bool:
        """The base node's own verdict, so a refused press can say why.
        It already folds in the latch, the low-battery bypass and the
        console switch. No base status means nothing can be vouched for."""
        cliff = self.node_status("base").get("cliff")
        return bool(cliff) and not cliff.get("blocks_forward", True)

    def cliff_guard_on(self) -> bool:
        """The base node's cliff.guard. Assume ON unless it says otherwise:
        a missing status must never read as "guard off"."""
        return self.node_status("base").get("cliff", {}).get("guard", True) is not False

    def cliff_reason(self) -> str:
        cliff = self.node_status("base").get("cliff")
        if not cliff:
            return "base node not running"
        return cliff.get("reason") or "cliff ahead"

    def apply_drive(self) -> None:
        direction = self.drive_state["direction"]
        signed = {"forward": self.speed, "backward": -self.speed}.get(direction, 0)
        steer = float(self.drive_state["steer"])
        self.manual_active = bool(signed or steer)
        msg = DriveCommand(speed=float(signed), steer=steer, source="web")
        msg.header.stamp = self.get_clock().now().to_msg()
        self.drive_pub.publish(msg)

    def _drive_tick(self) -> None:
        if not self.manual_active:
            return
        now = time.monotonic()
        # Stop manual forward driving at an edge, and say why. The base node
        # refuses the throttle regardless; this also clears the held
        # "forward" so the car does not resume on its own.
        # No dispatcher lock here: a Flask thread may hold it while waiting
        # on a service reply, and single assignments are atomic anyway.
        if self.drive_state["direction"] == "forward" and not self.cliff_safe():
            self.drive_state["direction"] = "stop"
            reason = self.cliff_reason()
            if self.last_event != reason:
                self.get_logger().warning(f"stopping forward drive: {reason}")
            self.last_event = reason
        # The UI resends held controls every 500 ms, so 1.5 s of silence
        # means the link or the browser has gone, not the driver.
        if now - self.last_command_at > config.COMMAND_WATCHDOG_SECONDS:
            self.drive_state = {"direction": "stop", "steer": 0.0}
            self.last_event = "link timeout, motors stopped"
        self.apply_drive()

    # ======================================================================
    # Power
    # ======================================================================
    CPUFREQ = "/sys/devices/system/cpu/cpufreq/policy0"

    def _read_cpufreq(self, name: str) -> str:
        try:
            with open(f"{self.CPUFREQ}/{name}", encoding="utf-8") as handle:
                return handle.read().strip()
        except OSError:
            return ""

    def _set_governor(self, governor: str) -> None:
        """All four cores share policy0. Writable by the service's group
        thanks to /etc/tmpfiles.d/walle-cpufreq.conf (setup_pi.sh)."""
        if not governor:
            return
        try:
            with open(f"{self.CPUFREQ}/scaling_governor", "w", encoding="utf-8") as handle:
                handle.write(governor)
            self.power_error = ""
        except OSError as exc:
            self.power_error = f"CPU governor unchanged: {exc.strerror or exc}"
            self.get_logger().warning(self.power_error, throttle_duration_sec=60.0)

    def _set_camera_fps(self, fps: float) -> None:
        """Cap the camera's frame rate (camera_ros FrameDurationLimits, in
        us). Asleep, 10 fps instead of 30 cuts both the JPEG encoding and the
        relay through this process by about two thirds. In a thread: the
        camera service may be slow to answer, and this runs on a timer."""
        if not fps:
            return
        duration = int(round(1_000_000 / float(fps)))

        def apply() -> None:
            error = self.set_params("camera", {"FrameDurationLimits": [duration, duration]})
            if error:
                self.get_logger().warning(f"camera frame rate unchanged: {error}",
                                          throttle_duration_sec=300.0)
        self._camera_job(apply)

    def _set_camera_paused(self, paused: bool) -> None:
        """Asleep (with PAUSE_CAMERA): stop the camera outright -- sensor
        idle, no frames, no JPEG work -- via camera_ros's "paused" parameter.
        A camera_ros without it gets the slowest frame rate instead. Awake:
        restart it, then put the full frame rate back (in that order, one
        thread, so the rate lands on the running camera)."""
        def apply() -> None:
            error = self.set_params("camera", {"paused": paused})
            if error and "not available" in error:
                return                              # no camera at all: nothing to slow down
            if error and paused:
                self.get_logger().warning(f"camera pause failed ({error}); slowest frame rate instead",
                                          throttle_duration_sec=300.0)
                self._set_camera_fps(CAMERA_SLOWEST_FPS)
            elif error:
                self.get_logger().warning(f"camera resume failed: {error}", throttle_duration_sec=300.0)
            if not paused:
                self._set_camera_fps(config.AWAKE_CAMERA_FPS)
        self._camera_job(apply)

    def _camera_job(self, job) -> None:
        """Camera parameter calls run in a background thread, one at a time:
        a camera that is crash-looping used to collect a new waiting thread
        every 30 s. A request made while one is running is dropped, except
        that the last one asked for runs after it (wake after sleep)."""
        with self._camera_job_lock:
            if self._camera_job_running:
                self._camera_job_next = job
                return
            self._camera_job_running = True

        def run(first) -> None:
            job_now = first
            while job_now is not None:
                try:
                    job_now()
                except Exception as exc:            # noqa: BLE001 -- never kill the console
                    self.get_logger().warning(f"camera setting failed: {exc!r}")
                with self._camera_job_lock:
                    job_now, self._camera_job_next = self._camera_job_next, None
                    if job_now is None:
                        self._camera_job_running = False
        threading.Thread(target=run, args=(job,), name="camera-params", daemon=True).start()

    def _camera_asleep(self) -> None:
        if config.PAUSE_CAMERA:
            self._set_camera_paused(True)
        else:
            self._set_camera_fps(self._sleep_camera_fps())

    def busy(self) -> str:
        """Why the robot is not idle, or '' if it is."""
        if self.manual_active:
            return "driving"
        if self.job:
            return f"Claude: {self.job}"
        if self.claude.busy:
            return "Claude is working"
        if self.mode() != "none":
            return f"mode {self.mode()}"
        if self.recorder.recording:
            return "recording a map"
        track = self.node_status("husky_track")
        if track.get("target") is not None:
            return "HuskyLens tracking"
        return ""

    def sleep(self, reason: str = "requested") -> dict:
        busy = self.busy()
        if busy and reason == "idle":
            return {"status": "error", "message": f"not idle: {busy}"}
        self.cancel_job()
        self.claude.abort()
        self.stop_autonomy()
        self.drive_state = {"direction": "stop", "steer": 0.0}
        self.apply_drive()
        self.manual_active = False
        self.sleeping = True
        self.power_pub.publish(String(data="sleep"))
        self._set_governor(config.SLEEP_GOVERNOR)
        self._camera_asleep()
        self._camera_reasserted = time.monotonic()
        threading.Thread(target=audio_link().stop_speaker, daemon=True).start()
        video = "camera paused" if config.PAUSE_CAMERA else "video stays on"
        self.last_event = f"asleep ({reason}) -- {video}, network on; any command wakes it"
        self.get_logger().info(self.last_event)
        return {"status": "ok", "sleeping": True}

    def wake(self, reason: str = "command") -> dict:
        self.last_activity = time.monotonic()
        if not self.sleeping:
            return {"status": "ok", "sleeping": False}
        self.sleeping = False
        self.awake_since = time.monotonic()
        self.power_pub.publish(String(data="awake"))
        self._set_governor(self.awake_governor)
        if config.PAUSE_CAMERA:
            self._set_camera_paused(False)      # restarts it, then sets the awake fps
        else:
            self._set_camera_fps(config.AWAKE_CAMERA_FPS)
        self.last_event = f"awake ({reason}) -- sensors back in a second or two"
        self.get_logger().info(self.last_event)
        return {"status": "ok", "sleeping": False}

    def power_status(self) -> dict:
        idle = time.monotonic() - self.last_activity
        mhz = self._read_cpufreq("scaling_cur_freq")
        return {"mode": "sleep" if self.sleeping else "awake",
                "idle_s": round(idle),
                "idle_timeout_s": config.IDLE_TIMEOUT_S,
                "busy": self.busy(),
                "governor": self._read_cpufreq("scaling_governor"),
                "camera": ("paused" if self.sleeping and config.PAUSE_CAMERA
                           else f"{self.camera_fps()} fps" if self.video_subs[1].active
                           else "idle (nobody watching)"),
                "cpu_mhz": int(mhz) // 1000 if mhz.isdigit() else None,
                "error": self.power_error}

    def _sleep_camera_fps(self) -> float:
        return CAMERA_SLOWEST_FPS if config.PAUSE_CAMERA else config.SLEEP_CAMERA_FPS

    def _camera_present(self) -> bool:
        """Is camera_ros's parameter service there? Cheap (graph lookup, no
        call). With no camera at all, nothing should keep calling it."""
        return self._client(SetParameters, "/camera/set_parameters").service_is_ready()

    def _slow_tick(self) -> None:
        # The camera service may restart mid-sleep (crash, manual restart)
        # and come back at full rate; re-assert the sleep rate now and then.
        if (self.sleeping and time.monotonic() - self._camera_reasserted > 30.0
                and self._camera_present()):
            self._camera_reasserted = time.monotonic()
            self._camera_asleep()
        if self.recorder.recording and self.imu_sub is None:
            self.imu_sub = self.create_subscription(Imu, "/imu/data", self._on_imu, SENSOR,
                                                    event_callbacks=NO_EVENTS)
        elif not self.recorder.recording and self.imu_sub is not None:
            self.destroy_subscription(self.imu_sub)
            self.imu_sub = None
            self.imu_tilt = (0.0, 0.0)
        if not self.sleeping:
            if self.busy():
                self.last_activity = time.monotonic()
            elif (config.IDLE_TIMEOUT_S
                  and time.monotonic() - self.last_activity > config.IDLE_TIMEOUT_S):
                self.sleep("idle")
        self.recorder.check()
        if self.recorder.recording:
            self.scan_sub.touch()           # the map recorder counts tilted scans
        for sub in (self.scan_sub, *self.video_subs):
            sub.expire()
        self.ui_state_pub.publish(String(data=dumps({"mode": self.mode(),
                                                     "wifi": self.wifi.status()})))

    def stop_autonomy(self) -> None:
        self.behaviour("none")
        self.vision("mode none")

    def mode(self) -> str:
        behaviour = self.node_status("behaviours").get("mode", "none")
        if behaviour != "none":
            return behaviour
        return self.node_status("vision").get("camera", {}).get("mode", "none")

    # ======================================================================
    # Command dispatch
    # ======================================================================
    # Held controls: the browser sends start, repeats and stop as separate
    # requests, which can arrive out of order. One older than the newest
    # already done for that page is dropped -- otherwise a late "lookleft"
    # after "LRstop" ran the head to its end, and a late repeat of "forward"
    # restarted the wheels after the button was let go.
    ORDERED = {"forward", "backward", "DS", "left", "right", "TS", "steer",
               "lookleft", "lookright", "LRstop", "up", "down", "UDstop"}

    def _stale(self, head: str, order) -> bool:
        if order is None or head not in self.ORDERED:
            return False
        cid, seq = order
        with self._lock:
            seen = self._command_seq
            if seq <= seen.get(cid, -1):
                return True
            seen.pop(cid, None)
            seen[cid] = seq                     # newest last, so the oldest page goes first
            while len(seen) > 32:
                seen.pop(next(iter(seen)))
        return False

    def execute(self, command, order=None) -> dict:
        if isinstance(command, dict):
            return self._execute_structured(command)
        if not isinstance(command, str):
            return {"status": "error", "message": "unsupported command type"}
        command = command.strip()
        if not command:
            return {"status": "error", "message": "empty command"}
        self.last_command_at = time.monotonic()
        head = command.split()[0]
        if self._stale(head, order):
            return {"status": "ok", "stale": True}
        if head not in ("sleep", "get_info"):
            self.wake(f"command {head}")
        argument = command[len(head):].strip()
        with self._lock:
            handler = EXACT.get(command)
            if handler:
                return handler(self) or {"status": "ok"}
            handler = PREFIX.get(head)
            if handler:
                return handler(self, argument) or {"status": "ok"}
            # legacy forms with the value glued on, e.g. "SiLeft2"
            for prefix, legacy in GLUED.items():
                rest = command[len(prefix):].strip()
                if command.startswith(prefix) and rest.isdigit():
                    return legacy(self, rest) or {"status": "ok"}
        return {"status": "error", "message": f"unknown command: {command}"}

    def _execute_structured(self, payload: dict) -> dict:
        title = payload.get("title") or payload.get("type")
        self.wake(f"command {title}")
        data = payload.get("data")
        if title == "findColorSet" and isinstance(data, (list, tuple)) and len(data) >= 3:
            self.vision(f"color {int(data[0])} {int(data[1])} {int(data[2])}")
            return {"status": "ok", "title": "findColorSet"}
        if title == "trackSelect" and isinstance(data, dict):
            self.behaviour("none")
            if self.mode() != "followDrive":
                self.vision("mode trackObject")
            self.vision(f"select {float(data.get('x', 0.5))} {float(data.get('y', 0.5))}")
            return {"status": "ok"}
        if title == "servo" and isinstance(data, dict):
            axis = SERVO_AXES.get(str(data.get("name")))
            if axis is None:
                return {"status": "error", "message": "unknown servo"}
            angle = float(data.get("angle", 90))
            self.gimbal(GimbalCommand.MOVE, pan=angle if axis == "pan" else NAN,
                        tilt=angle if axis == "tilt" else NAN)
            return {"status": "ok"}
        if title == "drive" and isinstance(data, dict):
            # {"speed": -100..100, "steer": -1..1} for scripted clients. One
            # message: resend at least every 0.5 s or the base node stops.
            self.drive_pub.publish(DriveCommand(speed=float(data.get("speed", 0)),
                                                steer=float(data.get("steer", 0)),
                                                source="script"))
            return {"status": "ok"}
        if title == "claudeAsk" and isinstance(data, dict):
            return self.claude.ask(str(data.get("prompt", "")))
        if title and str(title).startswith("claude"):
            return self._claude_tool(str(title), data if isinstance(data, dict) else {})
        if title == "leds" and isinstance(data, dict):
            self.leds(f"solid {int(data.get('r', 0))} {int(data.get('g', 0))} {int(data.get('b', 0))}")
            return {"status": "ok"}
        return {"status": "error", "message": f"unknown payload: {title}"}

    def _claude_tool(self, title: str, data: dict) -> dict:
        """Claude's tools (walle_mcp). Each is capped and guarded in skills.py."""
        try:
            if title == "claudeSurroundings":
                return {"status": "ok", **self.surroundings()}
            if title == "claudeLook":
                return self.look(data.get("pan_deg", 0.0), data.get("tilt_deg", 0.0))
            if title == "claudeSnapshot":
                return self.snapshot()
            if title == "claudeDrive":
                return self.drive_distance(data.get("distance_cm", 0.0), data.get("steer", 0.0),
                                           data.get("speed", 40.0))
            if title == "claudeExplore":
                return self.explore(data.get("seconds", 20.0))
            if title == "claudeHalt":
                return self.halt()
            if title == "claudeSay":
                return self.speak(data.get("text", ""), str(data.get("language", "en")))
            if title == "claudeWho":
                return self.who_is_there()
            if title == "claudeFindPeople":
                return self.find_people(bool(data.get("identify", True)))
            if title == "claudeHuskyMode":
                return self.husky_mode(data.get("mode", ""))
            if title == "claudeLearn":
                return self.learn(data.get("name", ""))
            if title == "claudeFollow":
                return self.follow(str(data.get("action", "start")), data.get("x", 0.5),
                                   data.get("y", 0.5))
            if title == "claudeTrack":
                return self.track(str(data.get("target", "off")))
            if title == "claudeLights":
                return self.lights(data.get("mode", ""), data.get("r", 0), data.get("g", 0),
                                   data.get("b", 0))
            if title == "claudeSleep":
                return self.sleep_after_turn()
        except (TypeError, ValueError) as exc:
            return {"status": "error", "message": f"bad arguments: {exc}"}
        return {"status": "error", "message": f"unknown payload: {title}"}

    # ======================================================================
    # Telemetry and health
    # ======================================================================
    def _down(self, name: str, **extra) -> dict:
        return {"available": False, "error": f"{name} node not running",
                "fault": f"{name} node not running", **extra}

    def telemetry(self) -> dict:
        base = self.node_status("base")
        power = self.node_status("power")
        gimbal = self.node_status("gimbal")
        vision = self.node_status("vision")
        behaviours = self.node_status("behaviours") or {"mode": "none", "detail": "", "distance": None}
        sonar = self.node_status("sonar") or {"healthy": False, "fault": "sonar node not running"}

        distance = behaviours.get("distance")
        if distance is None:
            distance = (sonar.get("front") or {}).get("distance")

        cliff = dict(power.get("cliff") or {"enabled": True, "healthy": False,
                                            "fault": "power node not running"})
        cliff.update({"guards_off": bool(base.get("guards_off")),
                      "guard": self.cliff_guard_on(),
                      "latched": base.get("cliff", {}).get("latched", False),
                      "blocks_forward": base.get("cliff", {}).get("blocks_forward", True)})

        encoders = dict(base.get("encoders") or self._down("base", blocked={}))
        odometry = base.get("odometry") or self._down("base")
        encoders["pose"] = {"x": odometry.get("x"), "y": odometry.get("y"),
                            "heading_deg": odometry.get("heading_deg")}
        lidar = self.node_status("lidar") or {"enabled": True, "available": False,
                                              "fault": "lidar node not running"}

        return {
            "uptime": round(time.monotonic() - self.started_at, 1),
            "ip": local_ip(),
            "speed": self.speed,
            "drive": dict(self.drive_state),
            "motors": base.get("motors") or {"left": 0, "right": 0, "steer_deg": 0,
                                             "refused": "base node not running"},
            "battery": power.get("battery") or {"available": False, "voltage": 0.0,
                                                "percent": 0, "low": False},
            "distance": distance,
            "mode": self.mode(),
            "behaviour": behaviours,
            "ranger": sonar,
            "camera": self._camera_status(vision),
            "servos": gimbal.get("servos", {}),
            "servo_home": gimbal.get("servo_home", {}),
            "gimbal_limits": gimbal.get("limits", {}),
            "leds": self.node_status("leds") or self._down("leds", mode="?"),
            "switches": {"state": {}, "blocked": {}},
            "imu": self.node_status("imu") or self._down("imu"),
            "encoders": encoders,
            "cliff": cliff,
            "lidar": lidar,
            "odometry": odometry,
            "mapping": self.recorder.status(),
            "drive_loop": base.get("drive_loop", {}),
            "steering": base.get("steering", {}),
            "ir": self.node_status("ir_remote") or self._down("ir_remote"),
            "night": vision.get("night") or self._down("vision"),
            "wifi": self.wifi.status(),
            "claude": {**self.claude.status(), "job": self.job, "voice": self.listener.status()},
            "cpu_temp": cpu_temperature(),
            "fan": fan_state(),
            "cpu": psutil.cpu_percent() if psutil else 0.0,
            "ram": psutil.virtual_memory().percent if psutil else 0.0,
            "last_event": self.last_event,
            "power": self.power_status(),
            "nodes": {name: bool(self.node_status(name)) for name in STATUS_NODES},
        }

    def _camera_status(self, vision: dict) -> dict:
        """The vision node's view, with the frame rate and liveness of the
        camera stream measured here whenever no camera mode is running."""
        camera = dict(vision.get("camera") or self._down("vision", mode="none"))
        if self.sleeping and config.PAUSE_CAMERA:
            camera.update({"fps": 0.0, "available": True, "error": "paused while asleep"})
        elif camera.get("mode", "none") == "none" and not self.video_subs[1].active:
            alive = self.count_publishers("/camera/image_raw/compressed") > 0
            camera.update({"fps": None, "available": alive,
                           "error": "" if alive else "camera service not running"})
        elif camera.get("mode", "none") == "none":
            fps = self.camera_fps()
            camera["fps"] = fps
            camera["available"] = fps > 0
            camera["error"] = "" if fps > 0 else "no frames from the camera service"
        return camera

    def health_items(self) -> list[dict]:
        """Every piece of hardware, in roughly power-on order. Absent on
        purpose (disabled in config) reports ok, not failed."""
        def item(name, ok, detail):
            return {"name": name, "ok": bool(ok), "detail": str(detail or "")}

        base = self.node_status("base")
        power = self.node_status("power")
        esp = self.node_status("esp32")
        lidar = self.node_status("lidar")
        vision = self._camera_status(self.node_status("vision"))
        imu = self.node_status("imu")
        leds = self.node_status("leds")
        ir = self.node_status("ir_remote")
        oled = self.node_status("oled")
        pwm = base.get("pwm", {})
        enc = base.get("encoders", {})
        battery = power.get("battery", {})
        cliff = power.get("cliff", {})
        steering = base.get("steering", {})
        devices = esp.get("devices") or {}
        raw = esp.get("raw") or {}

        def rawtxt(values) -> str:
            """'; raw a 1, b 2' -- the sensor's own numbers, for diagnosis."""
            if not values:
                return ""
            if isinstance(values, dict):
                values = ", ".join(f"{k} {v}" for k, v in values.items())
            return f"  [raw: {values}]"
        esp_missing = ("not found by the ESP32" if esp.get("link_up")
                       else "ESP32 board not connected" if esp else "esp32 node not running")
        items = [
            item("PCA9685 servo/motor driver", pwm.get("available"),
                 pwm.get("error") or ("0x5F" if pwm else "base node not running")),
            item("IMU (MPU6050)", imu.get("available"), imu.get("error")
                 or (f"pitch {imu.get('pitch')} roll {imu.get('roll')}" if imu
                     else "imu node not running")),
            item("ESP32 sensor board", esp.get("link_up"),
                 (f"fw {esp.get('firmware')}, up {esp.get('uptime_s')} s, "
                  f"{(esp.get('rates_hz') or {}).get('S')} Hz on {esp.get('port')}")
                 if esp.get("link_up") else (esp.get("error") or "no frames from the board")
                 if esp else "esp32 node not running"),
            item("ADC (ADS1115 on ESP32)", devices.get("ads"),
                 ("found" + rawtxt({k: f"{v} mV" for k, v in (raw.get("ads1115_mV") or {}).items()}))
                 if devices.get("ads") else esp_missing),
            item("Battery voltage", battery.get("present"),
                 (f"{battery.get('voltage')} V ({battery.get('percent')}%"
                  + (f", {battery['rest_v']} V at rest" if battery.get("rest_v") else "")
                  + (", full" if battery.get("full") else "")
                  + (f", {battery['ah_since_full']:.2f} Ah used since full"
                     if battery.get("ah_since_full") else "") + ")")
                 + (f" from {battery.get('voltage_source')}" if battery.get("voltage_source") else "")
                 if battery.get("present")
                 else "no reading" if battery else "power node not running"),
            *([] if devices.get("ltc2944") and not devices.get("ina219_battery") else [
            item("Battery current (INA219, R005)", devices.get("ina219_battery")
                     and battery.get("battery_ina219") is not None,
                     ((lambda b: f"{b['current_a']:+.3f} A ("
                       + ("charging" if b["current_a"] > 0.02 else "robot drawing" if b["current_a"] < -0.02
                          else "idle") + f"), {b['voltage']} V, {abs(b['current_a'] * b['voltage']):.1f} W")
                      (battery["battery_ina219"]) if battery.get("battery_ina219")
                      else esp_missing if not devices.get("ina219_battery") else "no reading")
                     + rawtxt(raw.get("battery_ina219"))),
            ]),
            item("Battery gauge (LTC2944, R005)", devices.get("ltc2944") and bool(raw.get("ltc2944")),
                 ((lambda b, t: f"{b['current_a']:+.3f} A ("
                   + ("charging" if b["current_a"] > 0.02 else "robot drawing" if b["current_a"] < -0.02
                      else "idle") + f"), {b['voltage']} V, {abs(b['current_a'] * b['voltage']):.1f} W, "
                   f"{t.get('temp_c')} C")
                  (battery["battery_ina219"], raw["ltc2944"])
                  if battery.get("battery_ina219") and raw.get("ltc2944")
                  else "found, no readings yet" if devices.get("ltc2944")
                  else esp_missing if not esp.get("link_up", True) else "not found (bus 1 or 2, 0x64)")
                 + rawtxt(raw.get("ltc2944"))),
            item("Charger current (INA219, USB-C)", devices.get("ina219") and battery.get("charger_a") is not None,
                 ((f"{battery.get('charger_a')} A in at {battery.get('charger_v')} V "
                  f"({abs(battery.get('charger_a') * battery.get('charger_v')):.1f} W)"
                  + ("; charger supplying" if battery.get("charger_a") > 0.05 else "; charger idle")
                  + ((f"; battery net {battery.get('current_a'):+} A ("
                      + ("charging" if battery.get("current_a") > 0.02 else
                         "the robot uses more than the charger gives" if battery.get("charger_a") > 0.05
                         else "discharging") + ")")
                     if battery.get("current_a") is not None else ""))
                 if battery.get("charger_a") is not None else esp_missing if not devices.get("ina219")
                 else "no reading") + rawtxt(raw.get("charger_ina219"))),
            item("Chargers (dividers on A0 / A3)", battery.get("chargers") is not None,
                 (lambda c: (("plugged in: " + ", ".join(c["plugged"])) if c.get("plugged") else "none plugged in")
                  + f"; DC jack {c.get('dc_jack_v')} V, USB-C {c.get('usb_c_v')} V")(battery["chargers"])
                 if battery.get("chargers") is not None else "power node not running"),
            item("Wheel encoders", enc.get("available"),
                 "; ".join(f"{k}: {v}" for k, v in (enc.get("blocked") or {}).items())
                 or (f"L {enc['counts']['left']}  R {enc['counts']['right']} counts"
                     if enc.get("counts") else "base node not running")
                 + rawtxt(raw.get("encoders_counts"))),
            item("Steering servo", bool(steering) and pwm.get("available"),
                 f"channel {steering.get('channel')}, "
                 f"{base.get('motors', {}).get('steer_deg', 0):.0f} deg" if steering
                 else "base node not running"),
            item("Front cliff sensor", (not cliff.get("enabled", True)) or cliff.get("healthy")
                 or cliff.get("fault") == "paused while asleep",
                 "disabled in config" if cliff.get("enabled") is False
                 else ((cliff.get("fault") or f"{cliff.get('voltage')} V") if cliff
                       else "power node not running")
                 + rawtxt({"front": f"{(raw.get('cliffs_mV') or {}).get('front')} mV"})),
            item("Rear cliff sensor", esp.get("cliff_rear_v") is not None,
                 ((lambda r: f"{esp.get('cliff_rear_v')} V, "
                   + (("DROP BEHIND" if r.get("detected") else f"floor (threshold {r.get('threshold')} V)")
                      if r.get("calibrated") else "guard off until calibrated: cliff_cal --rear"))
                  (power.get("cliff_rear") or {})
                  if esp.get("cliff_rear_v") is not None else esp_missing if not devices.get("ads")
                  else "no reading on A1")
                 + rawtxt({"rear": f"{(raw.get('cliffs_mV') or {}).get('rear')} mV"})),
        ]
        tofs = esp.get("tof", {})
        for which, label in (("front", "Front ToF (VL53L1X)"), ("rear", "Rear ToF (VL53L1X)"),
                             ("head", "Head ToF (VL53L1X)")):
            side = tofs.get(which, {})
            found = devices.get(f"tof_{which}")
            # "no echo" is a working sensor looking at open space
            ok = found and (side.get("healthy") or side.get("fault", "").startswith("no echo"))
            detail = (esp_missing if not found else side.get("fault")
                      or f"{side.get('distance', 0):.0f} cm")
            items.append(item(label, ok, detail + rawtxt(raw.get(f"tof_{which}"))))
        husky = esp.get("huskylens") or {}
        if esp.get("firmware") and esp["firmware"] >= 13:
            rec = esp.get("bus2_recoveries") or 0
            items.append(item("I2C bus 2", not devices.get("bus2_stuck"),
                              ("STUCK: a chip holds the bus low" if devices.get("bus2_stuck") else "ok")
                              + (f", freed {rec} time{'s' if rec != 1 else ''} since ESP32 boot" if rec else "")))
        items.append(item("HuskyLens", devices.get("huskylens") or esp.get("husky_power") is False,
                          ("switched off (robot asleep or turned off)" if esp.get("husky_power") is False
                           else f"{husky.get('mode', '?')} mode, {husky.get('learned', 0)} learned, "
                           f"{husky.get('seen', 0)} in view" if devices.get("huskylens")
                           else esp_missing)))
        radar = esp.get("radar") or {}
        targets = radar.get("targets") or []
        items.append(item("Human radar (LD2450)", devices.get("radar"),
                          ((f"{len(targets)} people: " + ", ".join(
                              f"{t['distance_m']} m at {t['bearing_deg']:+.0f}°" for t in targets))
                           if targets else "nobody in range") + f"; {radar.get('frames')} frames"
                          + rawtxt(raw.get("radar")) if devices.get("radar") else esp_missing))
        items += [
            item("Lidar", lidar.get("available"),
                 lidar.get("fault") or (f"{lidar.get('rate_hz')} Hz" if lidar
                                        else "lidar node not running")),
            item("Camera", vision.get("available"), vision.get("error") or (
                "running (video idle)" if vision.get("fps") is None else f"{vision.get('fps')} fps")),
            item("WS2812 lights", leds.get("available"), leds.get("error") or leds.get("mode")
                 or "leds node not running"),
            item("IR receiver", ir.get("available"), ir.get("error") or ("ready" if ir
                                                                         else "ir node not running")),
            item("OLED panel", oled.get("available") and devices.get("oled", True),
                 (esp_missing if devices.get("oled") is False else None) or oled.get("error")
                 or oled.get("controller") or "oled node not running"),
        ]
        from .audio import link as audio_link
        health = audio_link().health()
        reason = health.get("reason", "")
        items.append(item("Audio", health.get("available") or reason == "disabled in config",
                          reason))
        # No "Voice to text" row: checking Gemini is a paid API request, and the device
        # check can refresh every 2 s. stt.check() stays available for a manual test.
        return items

    def lidar_view(self) -> dict:
        """Everything the /lidar page draws. Angles are the C1's own
        (clockwise, its zero mark), as the page expects."""
        status = self.node_status("lidar")
        base = self.node_status("base")
        mask = self.node_status("scan_filter")
        self_mm = float(mask.get("fallback_m", 0.22)) * 1000.0
        points, nearest, own = [], None, 0
        self.scan_sub.touch()
        scan = self.scan
        if scan is not None:
            angle = scan.angle_min
            for r, q in zip(scan.ranges, scan.intensities or [0.0] * len(scan.ranges)):
                if math.isfinite(r):
                    c1 = (-math.degrees(angle)) % 360.0
                    mm = r * 1000.0
                    points.append([round(c1, 2), round(mm), int(q)])
                    if mm < self_mm:
                        own += 1
                    elif nearest is None or mm < nearest[1]:
                        nearest = (c1, mm)
                angle += scan.angle_increment
        return {
            "count": status.get("rotations", 0),
            "hz": status.get("rate_hz", 0.0),
            "points": points,
            "nearest": None if nearest is None else {"angle": round(nearest[0], 1),
                                                     "mm": round(nearest[1])},
            "own_points": own,
            "blind": status.get("blind", []),
            "self_mm": self_mm,
            "offset": base.get("laser_yaw_deg") or 0.0,
            "info": {**status.get("info", {}), "port": status.get("port", "")},
            "error": "" if status.get("available") else (status.get("fault")
                                                         or "lidar node not running"),
            "resyncs": status.get("resyncs", 0),
            # human radar targets, robot frame (x ahead, y left); None = radar not reporting
            "people": self._radar_for_map(),
        }

    def _radar_for_map(self):
        radar = self.node_status("esp32").get("radar") or {}
        if radar.get("age_s") is None or radar["age_s"] > 2.0:
            return None
        return radar.get("targets") or []

    def frames(self):
        """Multipart JPEG chunks for the MJPEG stream."""
        boundary = b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
        last = None
        while True:
            self.watch_video()
            with self.frame_condition:
                if self.frame is last:
                    self.frame_condition.wait(timeout=2.0)
                frame = self.frame
            if frame is None or frame is last:
                continue
            last = frame
            yield boundary + frame + b"\r\n"


# ===========================================================================
# Handlers. Each takes the bridge (and the argument string for PREFIX ones)
# and returns a result dict, or None for {"status": "ok"}.
# ===========================================================================
def _drive(direction: str | None = None, steer: float | None = None):
    def handler(b: Bridge):
        # A forward press is REFUSED at an edge, not accepted and cancelled
        # a tick later: pressing forward repeatedly used to ratchet the robot
        # over the edge a bruise at a time.
        if direction == "forward" and not b.cliff_safe():
            b.last_event = f"forward refused: {b.cliff_reason()}"
            b.drive_state["direction"] = "stop"
            b.apply_drive()
            return
        b.cancel_job()              # a person driving overrides Claude
        if direction is not None:
            b.drive_state["direction"] = direction
        if steer is not None:
            b.drive_state["steer"] = steer
        b.apply_drive()
    return handler


def _ir_steer(sign: int):
    return lambda b: _drive(steer=sign * float(config.IR_STEER_FRACTION))(b)


def _steer(b: Bridge, argument: str):
    """steer <-1..1>: fraction of the usable lock, positive left."""
    try:
        fraction = max(-1.0, min(1.0, float(argument)))
    except ValueError:
        return {"status": "error", "message": "steer takes -1..1"}
    b.drive_state["steer"] = fraction
    b.apply_drive()
    return {"status": "ok", "steer": fraction}


def _set_speed(b: Bridge, argument: str):
    try:
        b.speed = max(0, min(100, int(float(argument))))
    except ValueError:
        return {"status": "error", "message": "speed must be a number"}
    b.apply_drive()
    return {"status": "ok", "speed": b.speed}


def _speed_change(delta: int):
    def handler(b: Bridge):
        b.speed = max(10, min(100, b.speed + delta))
        b.apply_drive()
        return {"status": "ok", "speed": b.speed}
    return handler


_CAL_PARAMS = {"center": "steering.center_us", "left": "steering.left_lock_us",
               "right": "steering.right_lock_us"}
_CAL_KEYS = {"center": "center_us", "left": "left_lock_us", "right": "right_lock_us"}


def _steer_cal(b: Bridge, argument: str):
    """steerCal <center|left|right> <pulse us>: live calibration from the
    UI's sliders. The base node stops the car and points the wheels at that
    pulse so it can be judged."""
    parts = argument.split()
    try:
        which, pulse = parts[0], float(parts[1])
    except (IndexError, ValueError):
        return {"status": "error", "message": "usage: steerCal <center|left|right> <us>"}
    if which not in _CAL_PARAMS:
        return {"status": "error", "message": "expected center, left or right"}
    b.drive_state = {"direction": "stop", "steer": 0.0}
    b.apply_drive()
    error = b.set_params("base", {_CAL_PARAMS[which]: float(round(pulse))})
    if error:
        return {"status": "error", "message": error}
    steering = dict(b.node_status("base").get("steering", {}))
    steering[_CAL_KEYS[which]] = int(round(pulse))
    return {"status": "ok", "steering": steering}


def _steer_cal_result(name: str, key: str):
    def handler(b: Bridge):
        result = b.call_trigger(name)
        if result["status"] != "ok":
            return result
        try:
            return {"status": "ok", key: json.loads(result["message"])}
        except ValueError:
            return result
    return handler


def _stop_all(b: Bridge):
    b.cancel_job()
    b.claude.abort()
    b.drive_state = {"direction": "stop", "steer": 0.0}
    b.stop_autonomy()
    b.gimbal(GimbalCommand.STOP)
    b.apply_drive()


def _jog(axis: str, direction: int):
    def handler(b: Bridge):
        b.gimbal(GimbalCommand.JOG, pan=direction if axis == "pan" else NAN,
                 tilt=direction if axis == "tilt" else NAN)
    return handler


_NUDGE = {"left": ("pan", -1), "right": ("pan", +1), "up": ("tilt", -1), "down": ("tilt", +1)}


def _nudge(b: Bridge, argument: str):
    """nudge <left|right|up|down>: one fixed step of the camera, the same
    way the matching jog (lookleft, up...) turns it."""
    if argument not in _NUDGE:
        return {"status": "error", "message": "nudge takes left, right, up or down"}
    axis, sign = _NUDGE[argument]
    direction = b.node_status("gimbal").get("directions", {}).get(axis, -1)
    delta = sign * direction * float(config.GIMBAL_STEP_DEG)
    b.gimbal(GimbalCommand.RELATIVE, pan=delta if axis == "pan" else NAN,
             tilt=delta if axis == "tilt" else NAN)


def _behaviour(mode: str):
    def handler(b: Bridge):
        b.vision("mode none")
        b.behaviour(mode)
    return handler


def _cv_mode(mode: str):
    def handler(b: Bridge):
        b.behaviour("none")
        b.vision(f"mode {mode}")
    return handler


def _track_centre(b: Bridge):
    """Switch to tracking and lock the centre of frame in one step."""
    b.behaviour("none")
    b.vision("mode trackObject")
    b.vision("centre")


def _lights_toggle(b: Bridge):
    if b.node_status("leds").get("mode", "off") == "off":
        b.leds("breathe 40 70 200")
    else:
        b.leds("off")


def _servo_absolute(b: Bridge, argument: str):
    parts = argument.split()
    if len(parts) != 2:
        return {"status": "error", "message": "usage: servo <name> <angle>"}
    axis = SERVO_AXES.get(parts[0])
    if axis is None:
        return {"status": "error", "message": f"unknown servo '{parts[0]}'"}
    try:
        angle = float(parts[1])
    except ValueError:
        return {"status": "error", "message": "angle must be a number"}
    b.gimbal(GimbalCommand.MOVE, pan=angle if axis == "pan" else NAN,
             tilt=angle if axis == "tilt" else NAN)


def _trim(b: Bridge, argument: str, delta: float):
    gimbal = b.node_status("gimbal")
    channels = gimbal.get("channels", {"pan": 2, "tilt": 4})
    by_channel = {str(v): k for k, v in channels.items()}
    axis = argument if argument in channels else by_channel.get(argument.strip())
    if axis is None:
        return {"status": "error", "message": "unknown servo"}
    b.gimbal(GimbalCommand.TRIM, pan=delta if axis == "pan" else 0.0,
             tilt=delta if axis == "tilt" else 0.0)
    channel = channels[axis]
    home = float(gimbal.get("servo_home", {}).get(str(channel), 90.0)) + delta
    return {"status": "ok", "channel": channel, "home": home}


def _save_trim(b: Bridge, _argument: str = ""):
    result = b.call_trigger("/gimbal/save_home")
    b.gimbal(GimbalCommand.HOME)
    if result["status"] != "ok":
        return result
    return {"status": "ok", "saved": b.node_status("gimbal").get("servo_home", {})}


def _home_here(b: Bridge):
    """Make wherever the camera points now the home pose, and save it.
    Faster than 1-degree trims: jog it straight with the arrows, press once."""
    gimbal = b.node_status("gimbal")
    servos, homes = gimbal.get("servos"), gimbal.get("servo_home")
    channels = gimbal.get("channels", {"pan": 2, "tilt": 4})
    if not servos or not homes:
        return {"status": "error", "message": "gimbal node not running"}
    b.gimbal(GimbalCommand.STOP)
    deltas = {axis: float(servos[axis]) - float(homes[str(channels[axis])])
              for axis in ("pan", "tilt")}
    b.gimbal(GimbalCommand.TRIM, pan=deltas["pan"], tilt=deltas["tilt"])
    time.sleep(0.3)                      # let the trim land before saving it
    result = b.call_trigger("/gimbal/save_home")
    if result["status"] != "ok":
        return result
    return {"status": "ok", "home": {axis: round(float(servos[axis]), 1) for axis in deltas}}


def _reset_trim(b: Bridge):
    result = b.call_trigger("/gimbal/reset_home")
    return result if result["status"] != "ok" else {"status": "ok",
                                                     "home": {"2": 90.0, "4": 90.0}}


def _cliff_guard(b: Bridge, argument: str):
    """cliffGuard on|off: switch the cliff guard for this run only.

    Live parameters, never saved: restarting the robot always brings the
    guard back. For calibrating a remounted sensor, or driving on a surface
    the sensor misreads -- NOT for driving near an edge.
    """
    word = argument.strip()
    if word not in ("on", "off"):
        return {"status": "error", "message": "cliffGuard takes on or off"}
    enabled = word == "on"
    error = b.set_params("base", {"cliff.guard": enabled})
    if error:
        return {"status": "error", "message": error}
    behaviour_error = b.set_params("behaviours", {"cliff_check": enabled})
    if enabled:
        b.call_trigger("/base/cliff_reset")   # no stale latch from while it was off
    b.last_event = ("cliff guard ON" if enabled
                    else "CLIFF GUARD OFF until you switch it back on or restart")
    b.get_logger().warning(b.last_event)
    result = {"status": "ok", "guard": enabled}
    if behaviour_error:
        result["warning"] = f"behaviours: {behaviour_error}"
    return result


def _guards(b: Bridge, argument: str):
    """guards on|off: every movement guard -- cliff, front/rear ToF, lidar,
    stall -- for this run only, so the driver can squeeze through a tight spot
    on their own judgement. A live parameter on the base node, never saved:
    a restart always brings them back."""
    word = argument.strip()
    if word not in ("on", "off"):
        return {"status": "error", "message": "guards takes on or off"}
    enabled = word == "on"
    error = b.set_params("base", {"guards.off": not enabled})
    if error:
        return {"status": "error", "message": error}
    if enabled:
        b.call_trigger("/base/cliff_reset")   # no stale latch from while they were off
    b.last_event = ("movement guards ON" if enabled else
                    "ALL MOVEMENT GUARDS OFF (cliff, ToF, lidar) until you switch them back on or restart")
    b.get_logger().warning(b.last_event)
    return {"status": "ok", "guards": enabled}


# system <action>: the console's power menu. The commands match the sudoers
# rule walle_bringup installs (sudoers/walle-power) word for word.
SYSTEM_ACTIONS = {
    "restart-service": (["/usr/bin/systemctl", "--no-block", "restart", "walle.service"],
                        "Restarting the robot service -- back in about 30 seconds."),
    "reboot": (["/usr/bin/systemctl", "reboot"],
               "Restarting the Pi -- back in about a minute."),
    "shutdown": (["/usr/bin/systemctl", "poweroff"],
                 "Shutting down. Switch the power off once the Pi's green light stops blinking."),
}


def _system(b: Bridge, argument: str):
    action = SYSTEM_ACTIONS.get(argument.strip())
    if action is None:
        return {"status": "error", "message": f"system takes {', '.join(SYSTEM_ACTIONS)}"}
    command, message = action
    # Checked now, so a missing rule is reported instead of failing silently
    # after the reply has gone.
    allowed = subprocess.run(["sudo", "-n", "-l", *command], capture_output=True)
    if allowed.returncode != 0:
        return {"status": "error",
                "message": "not permitted -- run walle_bringup/scripts/setup_pi.sh once"}
    _stop_all(b)
    b.last_event = message
    b.get_logger().warning(f"console asked to {argument.strip()}")

    def run() -> None:
        time.sleep(1.0)                    # let the reply reach the browser first
        result = subprocess.run(["sudo", "-n", *command], capture_output=True, text=True)
        # Restarting the service stops this very process mid-call, which
        # reads as a failure with nothing on stderr; only report real errors.
        if result.returncode > 0 and result.stderr.strip():
            b.get_logger().error(f"{argument.strip()} failed: {result.stderr.strip()}")
    threading.Thread(target=run, daemon=True).start()
    return {"status": "ok", "message": message}


GIMBAL_LIMIT_WORDS = ("left", "right", "up", "down", "unlock", "lock", "reset")


def _gimbal_limit(b: Bridge, argument: str):
    """gimbalLimit <left|right|up|down>: the camera's current angle becomes
    that travel limit (saved). unlock = full servo travel to find an edge,
    lock = back to the saved limits, reset = back to the YAML defaults."""
    word = argument.strip()
    if word not in GIMBAL_LIMIT_WORDS:
        return {"status": "error", "message": f"gimbalLimit takes {', '.join(GIMBAL_LIMIT_WORDS)}"}
    if word in ("left", "right", "up", "down"):
        b.gimbal(GimbalCommand.STOP)          # set it where it is, not mid-jog
    b._say(b.gimbal_limit_pub, word)


def _lights_solid(b: Bridge, argument: str):
    parts = argument.split()
    if len(parts) != 3:
        return {"status": "error", "message": "usage: lights_solid <r> <g> <b>"}
    b.leds(f"solid {' '.join(parts)}")


def _brightness(b: Bridge, argument: str):
    try:
        b.leds(f"brightness {int(argument)}")
    except ValueError:
        return {"status": "error", "message": "brightness must be 0-255"}


def _cv_number(word: str):
    def handler(b: Bridge, argument: str):
        try:
            value = int(float(argument))
        except ValueError:
            return {"status": "error", "message": "expected a number"}
        b.vision(f"{word} {value}")
    return handler


def _husky(b: Bridge, argument: str):
    """husky mode <face|tracking|objects|line|colour|tag|classify> | learn <id> [name] |
    name <id> <name> | forget -- passed to the esp32 node."""
    words = argument.split()
    if not words or words[0] not in ("mode", "learn", "name", "forget"):
        return {"status": "error", "message": "husky mode|learn|name|forget ..."}
    b.husky_pub.publish(String(data=argument))
    return {"status": "ok"}


def _husky_track(b: Bridge, argument: str):
    """huskyTrack id <n> | near <x> <y> | off -- the gimbal keeps that HuskyLens
    target in the middle of the picture (and in the head ToF's beam)."""
    words = argument.split()
    if not words or words[0] not in ("id", "near", "off"):
        return {"status": "error", "message": "huskyTrack id <n> | near <x> <y> | off"}
    b.husky_track_pub.publish(String(data=argument))
    return {"status": "ok"}


def _scan(_b: Bridge):
    from walle_hardware.drivers import i2c
    return {"status": "ok", "devices": [f"0x{a:02X}" for a in i2c.scan()]}


def _no_switches(_b: Bridge):
    return {"status": "error", "message": "no LED/switch ports are wired on this car"}


def _wifi_mode(mode: str):
    def handler(b: Bridge):
        ok, message = b.wifi.set_mode(mode)
        return {"status": "ok" if ok else "error", "mode": message}
    return handler


EXACT = {
    # power
    "sleep": lambda b: b.sleep("requested"),
    "wake": lambda b: b.wake("requested"),
    # driving
    "forward": _drive(direction="forward"),
    "backward": _drive(direction="backward"),
    "DS": _drive(direction="stop"),
    "left": _drive(steer=1.0),          # full usable lock while held
    "right": _drive(steer=-1.0),
    "TS": _drive(steer=0.0),            # turn stop: wheels straight
    "irLeft": _ir_steer(+1),
    "irRight": _ir_steer(-1),
    "steerCalSave": _steer_cal_result("/base/steering_save", "saved"),
    "steerCalRevert": _steer_cal_result("/base/steering_revert", "steering"),
    "stop": _stop_all,
    "coast": lambda b: b.call_trigger("/base/coast"),
    # Release the cliff latch by hand -- for when the robot has been lifted
    # and moved, so the encoders never saw it back away from the edge.
    "cliffReset": lambda b: b.call_trigger("/base/cliff_reset"),
    "mapRecordStart": lambda b: b.recorder.start(),
    "mapRecordStop": lambda b: b.recorder.stop(),
    "odomReset": lambda b: b.call_trigger("/base/odom_reset"),
    "speed_up": _speed_change(+10),
    "speed_down": _speed_change(-10),
    # camera gimbal (original names)
    "lookleft": _jog("pan", -1),
    "lookright": _jog("pan", +1),
    "LRstop": _jog("pan", 0),
    "up": _jog("tilt", -1),
    "down": _jog("tilt", +1),
    "UDstop": _jog("tilt", 0),
    "home": lambda b: b.gimbal(GimbalCommand.HOME),
    # switch ports: nothing is wired to them on this car
    **{f"Switch_{n}_{s}": _no_switches for n in (1, 2, 3) for s in ("on", "off")},
    # behaviours (original names kept, clearer aliases added)
    "automatic": _behaviour("avoid"),
    "automaticOff": lambda b: b.behaviour("none"),
    "avoid": _behaviour("avoid"),
    "KD": _behaviour("keepDistance"),
    "keepDistance": _behaviour("keepDistance"),
    "keepDistanceOff": lambda b: b.behaviour("none"),
    "steadyCamera": _behaviour("steady"),
    "steadyCameraOff": lambda b: b.behaviour("none"),
    # vision
    "findColor": _cv_mode("findColor"),
    "motionGet": _cv_mode("watchDog"),
    "CVFL": _cv_mode("findlineCV"),
    "trackObject": _cv_mode("trackObject"),
    "followDrive": _cv_mode("followDrive"),
    "trackClear": lambda b: b.vision("clear"),
    "trackCentre": _track_centre,
    "trackCenter": _track_centre,
    "trackFollowOn": lambda b: b.vision("follow on"),
    "trackFollowOff": lambda b: b.vision("follow off"),
    "stopCV": _stop_all,
    "cvDriveOn": lambda b: b.vision("drive on"),
    "cvDriveOff": lambda b: b.vision("drive off"),
    # lights
    "police": lambda b: b.leds("police"),
    "policeOff": lambda b: b.leds("breathe 40 70 200"),
    "lights_off": lambda b: b.leds("off"),
    "lights_breathe": lambda b: b.leds("breathe 40 70 200"),
    "lights_rainbow": lambda b: b.leds("rainbow"),
    "lights_flow": lambda b: b.leds("flowing"),
    "lights_toggle": _lights_toggle,
    # buzzer
    "beep": lambda b: b.buzzer("beep"),
    "alert": lambda b: b.buzzer("alert"),
    "song": lambda b: b.buzzer("song"),
    "mute": lambda b: b.buzzer("mute"),
    # calibration and info
    "PWMINIT": lambda b: b.gimbal(GimbalCommand.HOME),
    "PWMD": _reset_trim,
    "trim_save": _save_trim,
    "home_here": _home_here,
    "trim_reset": _reset_trim,
    "get_info": lambda b: {"status": "ok", "title": "get_info", "data": b.telemetry()},
    "i2c_scan": _scan,
    "imu_calibrate": lambda b: b.call_trigger("/imu/calibrate"),
    # night vision
    "night_on": lambda b: b.vision("night on"),
    "night_off": lambda b: b.vision("night off"),
    "night_auto": lambda b: b.vision("night auto"),
    "night_manual": lambda b: b.vision("night manual"),
    # wifi mode -- bindable to the remote so it works with no network at all
    "wifi_ap": _wifi_mode("ap"),
    "wifi_auto": _wifi_mode("auto"),
    "wifi_client": _wifi_mode("client"),
    # Claude mode
    "claudeOn": lambda b: (threading.Thread(target=audio_link().warm_voices, daemon=True).start(),
                           b.claude.set_enabled(True))[1],
    "claudeOff": lambda b: (b.cancel_job(), b.claude.set_enabled(False))[1],
    "claudeNew": lambda b: b.claude.new_chat(),
    "claudeStop": lambda b: (b.halt(), b.claude.abort())[0],
}

PREFIX = {
    "nudge": _nudge,
    "wsB": _set_speed,
    "speed": _set_speed,
    "steer": _steer,
    "steerCal": _steer_cal,
    "servo": _servo_absolute,
    "SiLeft": lambda b, a: _trim(b, a, -1.0),
    "SiRight": lambda b, a: _trim(b, a, +1.0),
    "PWMMS": _save_trim,
    "lights_solid": _lights_solid,
    "gimbalLimit": _gimbal_limit,
    "cliffGuard": _cliff_guard,
    "guards": _guards,
    "system": _system,
    "profile": lambda b, a: (threading.Thread(target=profiler.run, args=(float(a or 20),),
                                              daemon=True).start(),
                             {"status": "ok", "message": "profiling; see ~/.walle/profile.txt"})[1],
    "brightness": _brightness,
    "husky": _husky,
    "huskyTrack": _husky_track,
    "CVFLColorSet": _cv_number("line_color"),
    "CVFLL1": _cv_number("line_row_1"),
    "CVFLL2": _cv_number("line_row_2"),
    "CVFLSP": _cv_number("threshold"),
    "threshold": _cv_number("threshold"),
}

# The Adeept clients send "SiLeft2" with no space; accept both spellings.
GLUED = {
    "SiLeft": lambda b, a: _trim(b, a, -1.0),
    "SiRight": lambda b, a: _trim(b, a, +1.0),
    "PWMMS": _save_trim,
    "wsB": _set_speed,
}
