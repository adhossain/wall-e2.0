"""
Passive buzzer on GPIO18, played with lgpio's PWM at the note's frequency.

Commands on /buzzer/command (std_msgs/String): beep | alert | song | mute
"""

from __future__ import annotations

import threading

from std_msgs.msg import String
from rclpy.node import Node

from .drivers import gpio
from .node_util import OK, WARN, StatusPublisher, declare, run

DEFAULTS = {"pin": 18, "status_hz": 0.5}

HAPPY_BIRTHDAY = [
    ("G4", 0.3), ("G4", 0.3), ("A4", 0.3), ("G4", 0.3), ("C5", 0.3), ("B4", 0.6),
    ("G4", 0.3), ("G4", 0.3), ("A4", 0.3), ("G4", 0.3), ("D5", 0.3), ("C5", 0.6),
    ("G4", 0.3), ("G4", 0.3), ("C5", 0.3), ("B4", 0.3), ("C5", 0.3), ("B4", 0.3), ("A4", 0.6),
    ("F5", 0.3), ("F5", 0.3), ("B4", 0.3), ("C5", 0.3), ("D5", 0.3), ("C5", 0.6),
]
TUNES = {
    "song": HAPPY_BIRTHDAY,
    "alert": [("C5", 0.12), (None, 0.06), ("C5", 0.12)],
    "beep": [("E6", 0.06)],
}
_SEMITONE = {"C": -9, "D": -7, "E": -5, "F": -4, "G": -2, "A": 0, "B": 2}


def frequency(note: str) -> float:
    """Scientific pitch ('A4' = 440 Hz, '#' / 'b' accidentals allowed)."""
    name, rest = note[0].upper(), note[1:]
    offset = _SEMITONE[name]
    if rest[:1] == "#":
        offset, rest = offset + 1, rest[1:]
    elif rest[:1] == "b":
        offset, rest = offset - 1, rest[1:]
    octave = int(rest)
    return 440.0 * 2.0 ** ((offset + 12 * (octave - 4)) / 12.0)


class BuzzerNode(Node):
    def __init__(self) -> None:
        super().__init__("buzzer")
        self.p = declare(self, DEFAULTS)
        self.error = ""
        self._handle = None
        try:
            self._handle = gpio.chip()
            gpio.lgpio.gpio_claim_output(self._handle, self.p.pin, 0)
        except Exception as exc:
            self.error = gpio.explain(exc)
            self._handle = None
            self.get_logger().warning(f"buzzer unavailable: {self.error}")
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self.playing = ""
        self.status = StatusPublisher(self, f"buzzer GPIO{self.p.pin}")
        self.create_subscription(String, "/buzzer/command", self._on_command, 10)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _tone(self, hz: float) -> None:
        lgpio = gpio.lgpio
        if hz:
            lgpio.tx_pwm(self._handle, self.p.pin, hz, 50.0)
        else:
            lgpio.tx_pwm(self._handle, self.p.pin, 0, 0)
            lgpio.gpio_write(self._handle, self.p.pin, 0)

    def _play(self, name: str) -> None:
        with self._lock:
            self._stop.clear()
            self.playing = name
            try:
                for note, duration in TUNES[name]:
                    if self._stop.is_set():
                        break
                    self._tone(frequency(note) if note else 0)
                    if self._stop.wait(duration):
                        break
            except Exception as exc:
                self.get_logger().debug(f"buzzer error: {exc}")
            finally:
                try:
                    self._tone(0)
                except Exception:
                    pass
                self.playing = ""

    def _on_command(self, msg: String) -> None:
        word = msg.data.strip()
        if word == "mute":
            self._stop.set()
            return
        if word not in TUNES:
            self.get_logger().warning(f"unknown buzzer command: {word}")
            return
        if self._handle is None:
            return
        self._stop.set()                 # a new tune interrupts the old one
        threading.Thread(target=self._play, args=(word,), daemon=True).start()

    def _publish_status(self) -> None:
        self.status.publish({"available": self._handle is not None, "error": self.error,
                             "playing": self.playing},
                            OK if self._handle is not None else WARN, self.error or "ok")

    def shutdown(self) -> None:
        self._stop.set()
        if self._handle is not None:
            try:
                self._tone(0)
            except Exception:
                pass


def main(args=None) -> None:
    run(BuzzerNode, args)


if __name__ == "__main__":
    main()
