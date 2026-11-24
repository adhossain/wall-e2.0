"""
The robot's beeps and tunes, played on the speaker (the Codec Zero sound
board) rather than the HAT's passive buzzer.

The HAT's buzzer sits on GPIO18, which is also the I2S bit clock the sound
board needs; claiming it as a GPIO output takes the pin away from the audio,
so the buzzer stays silent (it is soldered on, and the 1.5-3 MHz bit clock it
now sees is far above hearing). The tones are synthesised here and played
through ALSA's shared "walle_out" device (dmix, /etc/asound.conf), so they
mix with speech instead of waiting for it.

Commands on /buzzer/command (std_msgs/String): beep | alert | song | mute
"""

from __future__ import annotations

import math
import shutil
import struct
import subprocess
import threading

from std_msgs.msg import String
from rclpy.node import Node

from .node_util import OK, WARN, StatusPublisher, declare, run

DEFAULTS = {"device": "walle_out", "volume": 0.35, "status_hz": 0.5}
RATE = 22050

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


def render(tune, volume: float) -> bytes:
    """A tune as 16-bit mono PCM at RATE: sine notes with 5 ms fades (no
    clicks) and a short gap between repeated notes so they stay separate."""
    out = bytearray()
    amplitude = 32767 * max(0.0, min(1.0, volume))
    fade = int(RATE * 0.005)
    for note, duration in tune:
        count = int(RATE * duration)
        if not note:
            out += bytes(2 * count)
            continue
        step = 2 * math.pi * frequency(note) / RATE
        sound = max(count - int(RATE * 0.02), 1)
        for i in range(sound):
            edge = min(1.0, i / fade, (sound - i) / fade)
            out += struct.pack("<h", int(amplitude * edge * math.sin(step * i)))
        out += bytes(2 * (count - sound))
    return bytes(out)


class BuzzerNode(Node):
    def __init__(self) -> None:
        super().__init__("buzzer")
        self.p = declare(self, DEFAULTS)
        self.error = "" if shutil.which("aplay") else "aplay not installed (alsa-utils)"
        self._lock = threading.Lock()
        self._proc: subprocess.Popen | None = None
        self._cache: dict[str, bytes] = {}
        self.playing = ""
        self.status = StatusPublisher(self, f"beeps on the speaker ({self.p.device})")
        self.create_subscription(String, "/buzzer/command", self._on_command, 10)
        self.create_timer(1.0 / self.p.status_hz, self._publish_status)

    def _stop(self) -> None:
        with self._lock:
            proc, self._proc = self._proc, None
        if proc and proc.poll() is None:
            proc.kill()

    def _play(self, name: str) -> None:
        pcm = self._cache.get(name)
        if pcm is None:
            pcm = self._cache[name] = render(TUNES[name], self.p.volume)
        try:
            proc = subprocess.Popen(
                ["aplay", "-q", "-D", self.p.device, "-t", "raw", "-f", "S16_LE",
                 "-r", str(RATE), "-c", "1", "-"],
                stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        except OSError as exc:
            self.error = f"aplay: {exc}"
            return
        with self._lock:
            self._proc = proc
        self.playing = name
        try:
            _, err = proc.communicate(pcm, timeout=len(pcm) / (2 * RATE) + 5)
            if proc.returncode == 0:
                self.error = ""
            elif proc.returncode != -9:              # -9: interrupted by mute / a new tune
                self.error = f"speaker: {err.decode(errors='replace').strip()[:120] or proc.returncode}"
        except (subprocess.TimeoutExpired, OSError, ValueError):
            proc.kill()
        finally:
            if self.playing == name:
                self.playing = ""

    def _on_command(self, msg: String) -> None:
        word = msg.data.strip()
        if word == "mute":
            self._stop()
            return
        if word not in TUNES:
            self.get_logger().warning(f"unknown buzzer command: {word}")
            return
        self._stop()                     # a new tune interrupts the old one
        threading.Thread(target=self._play, args=(word,), daemon=True).start()

    def _publish_status(self) -> None:
        ok = not self.error
        self.status.publish({"available": ok, "error": self.error, "playing": self.playing,
                             "device": self.p.device},
                            OK if ok else WARN, self.error or "ok")

    def shutdown(self) -> None:
        self._stop()


def main(args=None) -> None:
    run(BuzzerNode, args)


if __name__ == "__main__":
    main()
