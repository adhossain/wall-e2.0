"""
IR remote on the HAT's 38 kHz receiver (GPIO12) -> /ir/key.

A cheap remote gives a physical controller that needs no phone, no browser
and no Wi-Fi -- exactly what you want when handing the robot to someone.

/ir/key (std_msgs/String) carries JSON: {"action", "pressed", "code"}.
Driving actions are momentary: "pressed" true while the button is held,
false when its repeats stop. Everything else is a single press. The web
bridge turns actions into the same commands the browser sends, so a button
behaves identically wherever it came from.

Parameters:
    learning     true = decode and report codes but do NOT act on them, so
                 mapping the "forward" button does not drive the robot off
                 the bench while you are still configuring it
    keymap_json  {"0x0F4": "forward", ...}; set it (the web UI does) and it
                 is saved to ~/.walle/ir_keymap.json. "" resets to defaults.
"""

from __future__ import annotations

import json
import threading
import time

from rcl_interfaces.msg import SetParametersResult
from std_msgs.msg import String
from rclpy.node import Node

from . import calibration
from .drivers import gpio
from .drivers.gpio_edges import EdgeWatcher
from .drivers.ir_decoder import IrDecoder
from .node_util import OK, WARN, StatusPublisher, declare, dumps, run

# Measured with this robot's own remote (Sony SIRC-12): full 12-bit frames.
DEFAULT_KEYMAP = {0x0F4: "forward", 0x0F5: "backward", 0x0B4: "left", 0x0B3: "right"}

ACTION_LABELS = {
    "forward": "Drive forward", "backward": "Drive backward",
    "left": "Steer left", "right": "Steer right",
    "stop": "Stop everything", "home": "Camera to home pose",
    "speed_up": "Go faster", "speed_down": "Go slower",
    "lights_toggle": "Lights on/off", "lights_breathe": "Lights: breathe",
    "lights_police": "Lights: police", "lights_rainbow": "Lights: rainbow",
    "lights_flow": "Lights: flowing", "lights_off": "Lights: off",
    "buzzer": "Beep", "buzzer_tune": "Play tune", "buzzer_alert": "Alert tone",
    "buzzer_mute": "Silence buzzer",
    "night_toggle": "Night vision on/off", "night_auto": "Night vision: auto",
    "wifi_ap": "Wi-Fi: access point", "wifi_auto": "Wi-Fi: automatic",
}
ACTIONS = list(ACTION_LABELS)
MOMENTARY = {"forward", "backward", "left", "right"}
# SIRC repeats a held button every ~45 ms. This covers a couple of missed
# repeats without letting the robot coast on after you let go.
HOLD_TIMEOUT = 0.20
HEARTBEAT_S = 0.5

DEFAULTS = {"pin": 12, "learning": False, "keymap_json": "", "status_hz": 2.0,
            # "lgpio" (proven) or "kernel" (event-driven, ~0 CPU idle, but on
            # 2026-11-08 every key decoded as 0x00B with it -- not trusted yet).
            "edge_source": "lgpio"}


def keymap_path():
    return calibration.config_dir() / "ir_keymap.json"


def parse_keymap(text: str) -> dict[int, str]:
    mapping = {}
    for code, action in json.loads(text).items():
        mapping[int(str(code), 0)] = str(action)
    return mapping


def load_keymap() -> dict[int, str]:
    try:
        return parse_keymap(keymap_path().read_text(encoding="utf-8")) or dict(DEFAULT_KEYMAP)
    except (OSError, ValueError, TypeError):
        return dict(DEFAULT_KEYMAP)


class IrNode(Node):
    def __init__(self) -> None:
        super().__init__("ir_remote")
        self.p = declare(self, DEFAULTS)
        self.keymap = parse_keymap(self.p.keymap_json) if self.p.keymap_json else load_keymap()
        self.learning = bool(self.p.learning)
        self.available = False
        self.error = ""
        self.last_code: int | None = None
        self.last_action = ""
        self.last_time = 0.0
        self.press_id = 0
        self._active: str | None = None
        self._last_emit = 0.0
        self._lock = threading.RLock()
        self._callback = None
        self._watcher = None
        self.edge_source = ""
        self.decoder = IrDecoder(self._dispatch, self._repeat)

        self.pub = self.create_publisher(String, "/ir/key", 10)
        self.status = StatusPublisher(self, f"IR receiver GPIO{self.p.pin}")
        self.add_on_set_parameters_callback(self._on_params)
        # edge_source "kernel": event-driven edges straight from the kernel (lgpio's
        # alert thread polls ~870 times a second even with no remote in use).
        # Not the default: with it every key decoded as the same wrong code.
        if self.p.edge_source == "kernel":
            try:
                self._watcher = EdgeWatcher(self.p.pin, self.decoder.edge, consumer="walle-ir")
                self.available, self.edge_source = True, "kernel line events"
            except OSError as exc:
                self.get_logger().info(f"IR: kernel line events unavailable ({exc}), using lgpio")
        if not self.available:
            try:
                handle = gpio.chip()
                lgpio = gpio.lgpio
                lgpio.gpio_claim_alert(handle, self.p.pin, lgpio.BOTH_EDGES)
                self._callback = lgpio.callback(
                    handle, self.p.pin, lgpio.BOTH_EDGES,
                    lambda _c, _g, level, tick: self.decoder.edge(level, tick) if level <= 1 else None)
                self.available, self.edge_source = True, "lgpio"
            except Exception as exc:
                self.error = gpio.explain(exc)
                self.get_logger().info(f"IR receiver unavailable: {self.error}")
        # A plain thread, idle on an Event until a key is held: an rclpy
        # timer at 20 Hz cost CPU every second the remote sat unused.
        self._held = threading.Event()
        self._running = True
        threading.Thread(target=self._release_loop, name="ir-release", daemon=True).start()
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _on_params(self, params) -> SetParametersResult:
        for param in params:
            if param.name == "learning":
                self.learning = bool(param.value)
            elif param.name == "keymap_json":
                text = str(param.value).strip()
                try:
                    mapping = parse_keymap(text) if text else dict(DEFAULT_KEYMAP)
                except (ValueError, TypeError, AttributeError) as exc:
                    return SetParametersResult(successful=False, reason=f"bad keymap: {exc}")
                with self._lock:
                    self.keymap = mapping
                    if self._active:
                        self._emit(self._active, False)
                        self._active = None
                if text:
                    path = keymap_path()
                    path.parent.mkdir(parents=True, exist_ok=True)
                    payload = {f"0x{c:03X}": a for c, a in sorted(mapping.items())}
                    path.write_text(json.dumps(payload, indent=2), encoding="utf-8")
                else:
                    try:
                        keymap_path().unlink()
                    except FileNotFoundError:
                        pass
        return SetParametersResult(successful=True)

    def _emit(self, action: str, pressed: bool) -> None:
        self._last_emit = time.monotonic()
        code = f"0x{self.last_code:03X}" if self.last_code is not None else ""
        self.pub.publish(String(data=dumps({"action": action, "pressed": pressed, "code": code})))

    def _dispatch(self, _address: int, command: int) -> None:
        with self._lock:
            now = time.monotonic()
            # A different code, or the same one after a clear gap, is a new
            # press rather than a hold repeat.
            if command != self.last_code or now - self.last_time > 0.5:
                self.press_id += 1
            self.last_code = command
            self.last_time = now
            action = self.keymap.get(command)
            self.last_action = action or f"0x{command:03X} (unmapped)"
            if self.learning or not action:
                return          # capture only; do not move the robot
            if action in MOMENTARY:
                if self._active != action:
                    if self._active:
                        self._emit(self._active, False)
                    self._active = action
                    self._emit(action, True)
                    self._held.set()
            else:
                self._emit(action, True)

    def _repeat(self) -> None:
        with self._lock:
            self.last_time = time.monotonic()

    def _release_loop(self) -> None:
        while self._running:
            self._held.wait()
            time.sleep(0.05)
            self._release_check()
            if self._active is None:
                self._held.clear()

    def _release_check(self) -> None:
        """A held button stops repeating when released; turn that into key-up.

        While it is still held, say so again every HEARTBEAT_S: the web
        bridge stops manual driving after 1.5 s without a command, and a
        button held longer than that is still a command.
        """
        with self._lock:
            now = time.monotonic()
            if self._active and now - self.last_time > HOLD_TIMEOUT:
                self._emit(self._active, False)
                self._active = None
            elif self._active and now - self._last_emit > HEARTBEAT_S:
                self._emit(self._active, True)

    def _publish_status(self) -> None:
        status = {
            "available": self.available,
            "error": self.error,
            "learning": self.learning,
            "last_code": None if self.last_code is None else f"0x{self.last_code:03X}",
            "last_action": self.last_action,
            "press_id": self.press_id,
            "keymap": {f"0x{c:03X}": a for c, a in sorted(self.keymap.items())},
            "edge_source": self.edge_source,
            "edges_dropped": self._watcher.dropped if self._watcher else None,
            "actions": ACTIONS,
            "labels": ACTION_LABELS,
        }
        self.status.publish(status, OK if self.available else WARN, self.error or "ok")

    def shutdown(self) -> None:
        self._running = False
        self._held.set()
        if self._watcher is not None:
            self._watcher.close()
        if self._callback is not None:
            try:
                self._callback.cancel()
            except Exception:
                pass
            gpio.free(self.p.pin)


def main(args=None) -> None:
    run(IrNode, args)


if __name__ == "__main__":
    main()
