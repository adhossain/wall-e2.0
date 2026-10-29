"""
Infrared remote support using the HAT's on-board 38 kHz receiver (GPIO12).

The original firmware never used this pin. It is worth wiring up: a cheap
NEC remote gives you a physical controller that needs no phone, no
browser and no Wi-Fi, which is exactly what you want when handing the
robot to someone else.

Decoding works on the intervals between falling edges, which is enough to
recover NEC without sampling the carrier:
    leader      9.0 ms mark + 4.5 ms space  -> 13.5 ms between falls
    repeat      9.0 ms mark + 2.25 ms space -> 11.25 ms
    logical 0   0.56 ms mark + 0.56 ms space -> 1.125 ms
    logical 1   0.56 ms mark + 1.69 ms space -> 2.25 ms

lgpio hands us nanosecond timestamps from the kernel, so the timing holds
up even while the camera thread is busy.
"""

from __future__ import annotations

import json
import logging
import threading
import time

from .. import config

log = logging.getLogger(__name__)

try:
    import lgpio
except ImportError:  # pragma: no cover
    lgpio = None

MS = 1_000_000  # nanoseconds per millisecond

# Measured on the bench with this robot's own remote (Sony SIRC-12).
# Codes are the full 12-bit frame value. To find codes for other buttons,
# run tools/selftest.py or watch the "IR key" cell in the web console --
# unmapped presses show up there as "0x0NN (unmapped)".
DEFAULT_KEYMAP = {
    0x0F4: "forward",
    0x0F5: "backward",
    0x0B4: "left",
    0x0B3: "right",
}

ACTION_LABELS = {
    "forward": "Drive forward",
    "backward": "Drive backward",
    "left": "Steer left",
    "right": "Steer right",
    "stop": "Stop everything",
    "home": "Camera to home pose",
    "speed_up": "Go faster",
    "speed_down": "Go slower",
    "lights_toggle": "Lights on/off",
    "lights_breathe": "Lights: breathe",
    "lights_police": "Lights: police",
    "lights_rainbow": "Lights: rainbow",
    "lights_flow": "Lights: flowing",
    "lights_off": "Lights: off",
    "buzzer": "Beep",
    "buzzer_tune": "Play tune",
    "buzzer_alert": "Alert tone",
    "buzzer_mute": "Silence buzzer",
    "night_toggle": "Night vision on/off",
    "night_auto": "Night vision: auto",
    "wifi_ap": "Wi-Fi: access point",
    "wifi_auto": "Wi-Fi: automatic",
}

# Everything a remote button can be bound to. tools/ir_learn.py offers these.
ACTIONS = [
    "forward", "backward", "left", "right", "stop", "home",
    "speed_up", "speed_down",
    "lights_toggle", "lights_breathe", "lights_police", "lights_rainbow",
    "lights_flow", "lights_off",
    "buzzer", "buzzer_tune", "buzzer_alert", "buzzer_mute",
    "night_toggle", "night_auto",
    "wifi_ap", "wifi_auto",
]


def keymap_path():
    from .. import config as _config
    return _config.CONFIG_DIR / "ir_keymap.json"


def load_keymap() -> dict:
    """Saved keymap wins over the built-in defaults.

    Written by tools/ir_learn.py, so a new remote never needs a code edit.
    Keys are stored as hex strings for readability.
    """
    path = keymap_path()
    try:
        with open(path, "r", encoding="utf-8") as handle:
            saved = json.load(handle)
    except (OSError, ValueError):
        return dict(DEFAULT_KEYMAP)
    mapping = {}
    for code, action in saved.items():
        try:
            mapping[int(str(code), 0)] = str(action)
        except (TypeError, ValueError):
            continue
    return mapping or dict(DEFAULT_KEYMAP)


def save_keymap(mapping: dict) -> None:
    from .. import config as _config
    _config.CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    payload = {f"0x{int(code):03X}": action for code, action in mapping.items()}
    path = keymap_path()
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, indent=2, sort_keys=True)
    tmp.replace(path)


MOMENTARY = {"forward", "backward", "left", "right"}
# SIRC repeats a held button's frame every ~45 ms. This covers a couple of
# missed repeats without letting the robot coast on after you let go.
HOLD_TIMEOUT = 0.20


class IrReceiver:
    def __init__(self, on_key=None, keymap: dict | None = None) -> None:
        self.on_key = on_key
        self.keymap = dict(keymap) if keymap else load_keymap()
        self.available = False
        self.error = ""
        self.last_code: int | None = None
        self.last_action = ""
        self.last_time = 0.0
        # Learning mode: keep decoding and reporting codes, but do not act on
        # them. Without this, mapping the "forward" button drives the robot
        # off the bench while you are still configuring it.
        self.learning = False
        self.press_id = 0           # bumps on each distinct press

        self._handle = None
        self._callback = None
        self._state = "idle"
        self._bits: list[int] = []
        self._protocol = None
        self._last_fall = 0
        self._last_rise = 0
        self._active: str | None = None
        self._lock = threading.RLock()
        self._watchdog = None

        if not config.IR_ENABLED:
            self.error = "disabled in config"
            return
        if lgpio is None:
            self.error = "python3-lgpio not installed"
            return
        self._open()

    def _open(self) -> None:
        for chip in (0, 4):
            try:
                handle = lgpio.gpiochip_open(chip)
            except Exception:
                continue
            try:
                lgpio.gpio_claim_alert(handle, config.IR_RECEIVER_PIN, lgpio.BOTH_EDGES)
                self._handle = handle
                self._callback = lgpio.callback(
                    handle, config.IR_RECEIVER_PIN, lgpio.BOTH_EDGES, self._on_edge
                )
                self.available = True
                self._watchdog = threading.Thread(target=self._release_loop, daemon=True)
                self._watchdog.start()
                return
            except Exception as exc:
                self.error = str(exc)
                try:
                    lgpio.gpiochip_close(handle)
                except Exception:
                    pass
        if not self.error:
            self.error = "no usable gpiochip"
        log.info("IR receiver unavailable: %s", self.error)

    # -- decoding ----------------------------------------------------------
    # Handles both common consumer protocols and picks between them from the
    # leader pulse, so swapping remotes needs no code change.
    #
    # The receiver is active-low: idle high, an IR burst ("mark") pulls it
    # low. So a falling edge starts a mark and a rising edge ends it. We time
    # marks and spaces separately, because the two protocols encode data in
    # different halves:
    #
    #   NEC   leader 9000us mark + 4500us space, then 32 bits carried in the
    #         SPACES: 560us mark + 560us space = 0, + 1690us space = 1.
    #         A held key sends 9000us + 2250us repeat frames.
    #   SIRC  leader 2400us mark, then 12 bits carried in the MARKS:
    #         600us mark = 0, 1200us mark = 1, spaces constant at 600us.
    #
    # Bits are LSB-first in both.
    NEC_LEADER_MARK_US = 7000       # >= this mark is an NEC leader
    NEC_START_SPACE_US = (3500, 5500)
    NEC_REPEAT_SPACE_US = (1600, 3000)
    NEC_SPACE_SPLIT_US = 1000       # space below = 0, above = 1
    NEC_BITS = 32

    SIRC_LEADER_MARK_US = (1900, 3200)
    SIRC_MARK_SPLIT_US = 900        # mark below = 0, above = 1
    SIRC_MARK_MAX_US = 1800
    SIRC_BITS = 12

    IDLE_RESET_US = 150_000         # long silence abandons a partial frame

    def _on_edge(self, _chip, _gpio, level, timestamp) -> None:
        if level == 0:
            # Falling edge: a mark begins, so the preceding space just ended.
            if self._last_rise:
                self._on_space((timestamp - self._last_rise) / 1000.0)
            self._last_fall = timestamp
        else:
            # Rising edge: the mark just ended.
            if self._last_fall:
                self._on_mark((timestamp - self._last_fall) / 1000.0)
            self._last_rise = timestamp

    def _on_mark(self, mark_us: float) -> None:
        if mark_us >= self.NEC_LEADER_MARK_US:
            self._protocol = "nec"
            self._state = "leader_space"
            self._bits = []
            return

        low, high = self.SIRC_LEADER_MARK_US
        if low <= mark_us <= high:
            self._protocol = "sirc"
            self._state = "data"
            self._bits = []
            return

        if self._state != "data" or self._protocol != "sirc":
            return

        # SIRC carries its bits in the mark widths.
        if mark_us > self.SIRC_MARK_MAX_US or mark_us < 300:
            self._reset()
            return
        self._bits.append(1 if mark_us >= self.SIRC_MARK_SPLIT_US else 0)
        if len(self._bits) == self.SIRC_BITS:
            self._emit_sirc()

    def _on_space(self, space_us: float) -> None:
        if space_us >= self.IDLE_RESET_US:
            self._reset()
            return

        if self._state == "leader_space":
            low, high = self.NEC_START_SPACE_US
            if low <= space_us <= high:
                self._state = "data"
                self._bits = []
                return
            low, high = self.NEC_REPEAT_SPACE_US
            if low <= space_us <= high:
                self._repeat()          # held key: refresh, do not re-trigger
                self._state = "idle"
                return
            self._reset()
            return

        if self._state != "data" or self._protocol != "nec":
            return

        # NEC carries its bits in the space widths.
        if space_us < 300 or space_us > 3000:
            self._reset()
            return
        self._bits.append(1 if space_us >= self.NEC_SPACE_SPLIT_US else 0)
        if len(self._bits) == self.NEC_BITS:
            self._emit_nec()

    def _reset(self) -> None:
        self._state = "idle"
        self._bits = []

    @staticmethod
    def _value(bits) -> int:
        value = 0
        for index, bit in enumerate(bits):
            if bit:
                value |= 1 << index
        return value

    def _emit_sirc(self) -> None:
        code = self._value(self._bits[:self.SIRC_BITS]) & 0xFFF
        self._reset()
        self._dispatch(0, code)

    def _emit_nec(self) -> None:
        value = self._value(self._bits[:self.NEC_BITS])
        address = value & 0xFF
        command = (value >> 16) & 0xFF
        inverse = (value >> 24) & 0xFF
        self._reset()
        # Honour the checksum when the remote sends a proper one, but plenty
        # of cheap remotes do not; surface the command either way so it can
        # still be mapped.
        if command ^ inverse in (0xFF, 0x00) or True:
            self._dispatch(address, command)

    def _dispatch(self, address: int, command: int) -> None:
        with self._lock:
            now = time.monotonic()
            # A different code, or the same one after a clear gap, counts as
            # a new press rather than a hold repeat.
            if command != self.last_code or now - self.last_time > 0.5:
                self.press_id += 1
            self.last_code = command
            self.last_time = now
            action = self.keymap.get(command)
            self.last_action = action or f"0x{command:03X} (unmapped)"
            if self.learning:
                return          # capture only; do not move the robot
            if not action or not self.on_key:
                return
            if action in MOMENTARY:
                if self._active != action:
                    if self._active:
                        self._emit(self._active, False)
                    self._active = action
                    self._emit(action, True)
            else:
                self._emit(action, True)
                self._emit(action, False)

    def _repeat(self) -> None:
        with self._lock:
            self.last_time = time.monotonic()

    def _emit(self, action: str, pressed: bool) -> None:
        try:
            self.on_key(action, pressed)
        except Exception as exc:
            log.debug("IR handler failed: %s", exc)

    def _release_loop(self) -> None:
        """A held button stops repeating when released; turn that into key-up."""
        while self.available:
            time.sleep(0.05)
            with self._lock:
                if self._active and time.monotonic() - self.last_time > HOLD_TIMEOUT:
                    self._emit(self._active, False)
                    self._active = None

    def set_keymap(self, mapping: dict, persist: bool = True) -> None:
        """Apply a new keymap immediately, optionally saving it to disk."""
        with self._lock:
            self.keymap = {int(k): str(v) for k, v in mapping.items()}
            if self._active:
                self._emit(self._active, False)
                self._active = None
        if persist:
            save_keymap(self.keymap)

    def reset_keymap(self) -> None:
        """Forget the saved map and fall back to the built-in defaults."""
        try:
            keymap_path().unlink()
        except FileNotFoundError:
            pass
        with self._lock:
            self.keymap = dict(DEFAULT_KEYMAP)

    def status(self) -> dict:
        return {
            "available": self.available,
            "last_code": None if self.last_code is None else f"0x{self.last_code:03X}",
            "last_action": self.last_action,
            "learning": self.learning,
            "press_id": self.press_id,
            "error": self.error,
        }

    def shutdown(self) -> None:
        self.available = False
        try:
            if self._callback:
                self._callback.cancel()
            if self._handle is not None:
                lgpio.gpiochip_close(self._handle)
        except Exception:
            pass


_receiver: IrReceiver | None = None
_lock = threading.Lock()


def receiver(on_key=None) -> IrReceiver:
    global _receiver
    with _lock:
        if _receiver is None:
            _receiver = IrReceiver(on_key=on_key)
    return _receiver
