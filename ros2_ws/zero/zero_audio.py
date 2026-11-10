#!/usr/bin/env python3
"""
Wall-E audio on the Pi Zero: the DA7212 board's speaker and mic, served to
the Pi 4 over the USB link only (192.168.7.2:8081 -- nothing on Wi-Fi).

    GET  /health    {"ok": true, ...}
    GET  /mic       raw 48 kHz stereo S16LE until the client disconnects
    POST /speaker   raw 48 kHz stereo S16LE body (Content-Length or chunked)
    GET  /volume    {"percent": N}
    POST /volume    {"percent": N}           saved, re-applied at start
    POST /power     {"mode": "sleep"|"awake"}

The codec only does 48 kHz stereo; the Pi 4 converts to and from what the
browser uses. Speaker audio goes into one long-lived aplay, so a chunk costs
a pipe write instead of a process start -- per-chunk aplay was the
multi-second lag. The mic is one arecord shared by every listener (the
capture device can only be opened once).
"""

from __future__ import annotations

import json
import logging
import os
import queue
import re
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HOST = os.environ.get("ZERO_AUDIO_HOST", "192.168.7.2")
PORT = int(os.environ.get("ZERO_AUDIO_PORT", "8081"))
PRESET = os.environ.get("ZERO_AUDIO_PRESET",
                        "/etc/zero-audio/Codec_Zero_OnboardMIC_record_and_SPK_playback.state")
STATE_DIR = os.environ.get("STATE_DIRECTORY", "/var/lib/zero-audio")
VOLUME_FILE = os.path.join(STATE_DIR, "volume")
GOVERNOR = os.environ.get("ZERO_AUDIO_GOVERNOR",
                          "/sys/devices/system/cpu/cpufreq/policy0/scaling_governor")
FORMAT = ["-f", "S16_LE", "-r", "48000", "-c", "2", "-t", "raw"]
MIC_CHUNK = 9600                 # 50 ms of 48 kHz stereo S16
SPEAKER_IDLE_S = 3.0             # close aplay after this much silence
# The board's PH2.0 speaker connector is driven by the Headphone stage; the
# SPK preset leaves it muted, so it is set (and unmuted) after the preset.
VOLUME_CONTROL = "Headphone"
DEFAULT_VOLUME = 100

log = logging.getLogger("zero-audio")


def find_card() -> tuple[str, str]:
    """(index, name) of the codec card -- not assumed to be card 0."""
    out = subprocess.run(["aplay", "-l"], capture_output=True, text=True).stdout
    for line in out.splitlines():
        m = re.match(r"card (\d+): (\S+) \[(.*?)\]", line)
        if m and re.search(r"zero|da721", line, re.IGNORECASE):
            return m.group(1), m.group(2)
    return "0", "unknown"


CARD, CARD_NAME = "0", "unknown"


def device() -> str:
    return f"plughw:{CARD},0"


# -- volume ---------------------------------------------------------------
def load_volume() -> int:
    try:
        with open(VOLUME_FILE, encoding="utf-8") as handle:
            return max(0, min(100, int(handle.read().strip())))
    except (OSError, ValueError):
        return DEFAULT_VOLUME


def set_volume(percent: int, save: bool = True) -> int:
    percent = max(0, min(100, int(percent)))
    subprocess.run(["amixer", "-q", "-c", CARD, "sset", VOLUME_CONTROL, f"{percent}%", "unmute"],
                   check=False, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    if save:
        try:
            os.makedirs(STATE_DIR, exist_ok=True)
            with open(VOLUME_FILE, "w", encoding="utf-8") as handle:
                handle.write(str(percent))
        except OSError as exc:
            log.warning("could not save volume: %s", exc)
    return percent


def get_volume() -> int:
    out = subprocess.run(["amixer", "-c", CARD, "sget", VOLUME_CONTROL],
                         capture_output=True, text=True).stdout
    m = re.search(r"\[(\d+)%\]", out)
    return int(m.group(1)) if m else load_volume()


# -- speaker --------------------------------------------------------------
class Speaker:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.last = 0.0
        threading.Thread(target=self._reaper, daemon=True).start()

    @property
    def active(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def write(self, data: bytes) -> None:
        with self.lock:
            if not self.active:
                # 1 s buffer. 200 ms was too thin: any hiccup in delivery
                # emptied it, and this codec takes ~1.2 s to restart after an
                # underrun, so long speech broke up every 2-3 s (measured
                # 2026-11-11). With 1 s the same sentence played unbroken.
                # Costs ~0.8 s more delay on the console's talk-through.
                self.proc = subprocess.Popen(
                    ["aplay", "-q", "-D", device(), *FORMAT, "--buffer-time=1000000", "-"],
                    stdin=subprocess.PIPE, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            try:
                self.proc.stdin.write(data)
                self.proc.stdin.flush()
            except (BrokenPipeError, OSError):
                self._close()
                raise
            self.last = time.monotonic()

    def close(self) -> None:
        with self.lock:
            self._close()

    def _close(self) -> None:
        if self.proc is None:
            return
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=1.0)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()
        self.proc = None

    def _reaper(self) -> None:
        while True:
            time.sleep(1.0)
            if self.active and time.monotonic() - self.last > SPEAKER_IDLE_S:
                self.close()


# -- mic ------------------------------------------------------------------
class Mic:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.listeners: set[queue.Queue] = set()
        self.thread: threading.Thread | None = None

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=40)
        with self.lock:
            self.listeners.add(q)
            if self.thread is None:
                self.thread = threading.Thread(target=self._run, daemon=True)
                self.thread.start()
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self.lock:
            self.listeners.discard(q)

    def _run(self) -> None:
        proc = subprocess.Popen(["arecord", "-q", "-D", device(), *FORMAT, "-"],
                                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        log.info("mic open")
        try:
            while True:
                with self.lock:
                    if not self.listeners:
                        break
                    listeners = list(self.listeners)
                chunk = proc.stdout.read(MIC_CHUNK)
                if not chunk:
                    break
                for q in listeners:
                    self._put(q, chunk)
        finally:
            proc.kill()
            proc.wait()
            with self.lock:
                for q in self.listeners:         # tell any listener left that it ended
                    self._put(q, b"")
                self.listeners.clear()
                self.thread = None
            log.info("mic closed")

    @staticmethod
    def _put(q: queue.Queue, chunk: bytes) -> None:
        if q.full():                             # a slow client drops its oldest audio
            try:
                q.get_nowait()
            except queue.Empty:
                pass
        q.put_nowait(chunk)


# -- power ----------------------------------------------------------------
def read_governor() -> str:
    try:
        with open(GOVERNOR, encoding="utf-8") as handle:
            return handle.read().strip()
    except OSError:
        return ""


AWAKE_GOVERNOR = ""
POWER = {"mode": "awake"}


def set_power(mode: str) -> dict:
    governor = "powersave" if mode == "sleep" else (AWAKE_GOVERNOR or "ondemand")
    if mode == "sleep":
        speaker.close()
    POWER["mode"] = mode
    try:
        with open(GOVERNOR, "w", encoding="utf-8") as handle:
            handle.write(governor)
        result = {"mode": mode, "governor": governor}
    except OSError as exc:
        result = {"mode": mode, "governor": read_governor(), "error": str(exc)}
    log.info("power %s (governor %s)", mode, result["governor"])
    return result


speaker = Speaker()
mic = Mic()


# -- HTTP -----------------------------------------------------------------
class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"          # keep-alive: the Pi 4 reuses one connection

    def log_message(self, fmt, *args) -> None:
        pass

    def _json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _body_json(self) -> dict:
        length = int(self.headers.get("Content-Length") or 0)
        return json.loads(self.rfile.read(length) or b"{}")

    def do_GET(self) -> None:
        if self.path.startswith("/health"):
            return self._json({"ok": True, "card": CARD_NAME, "device": device(),
                               "rate": 48000, "channels": 2,
                               "speaker_active": speaker.active,
                               "mic_listeners": len(mic.listeners),
                               "volume": get_volume(), "power": POWER["mode"]})
        if self.path.startswith("/volume"):
            return self._json({"percent": get_volume()})
        if self.path.startswith("/mic"):
            return self._mic()
        self._json({"error": "not found"}, 404)

    def do_POST(self) -> None:
        try:
            if self.path.startswith("/speaker"):
                return self._speaker()
            if self.path.startswith("/volume"):
                return self._json({"percent": set_volume(int(self._body_json()["percent"]))})
            if self.path.startswith("/power"):
                mode = str(self._body_json().get("mode", ""))
                if mode not in ("sleep", "awake"):
                    return self._json({"error": "mode must be sleep or awake"}, 400)
                return self._json(set_power(mode))
        except (ValueError, KeyError, TypeError) as exc:
            return self._json({"error": str(exc)}, 400)
        self._json({"error": "not found"}, 404)

    def do_PUT(self) -> None:
        """curl -T streams with PUT: accept it for the speaker."""
        if self.path.startswith("/speaker"):
            return self._speaker()
        self._json({"error": "not found"}, 404)

    def _speaker(self) -> None:
        try:
            if self.headers.get("Transfer-Encoding", "").lower() == "chunked":
                while True:
                    size = int(self.rfile.readline().split(b";")[0].strip() or b"0", 16)
                    if size == 0:
                        self.rfile.readline()
                        break
                    speaker.write(self.rfile.read(size))
                    self.rfile.readline()
            else:
                remaining = int(self.headers.get("Content-Length") or 0)
                while remaining > 0:
                    data = self.rfile.read(min(65536, remaining))
                    if not data:
                        break
                    speaker.write(data)
                    remaining -= len(data)
        except (BrokenPipeError, OSError) as exc:
            return self._json({"error": f"speaker failed: {exc}"}, 503)
        self.send_response(204)
        self.send_header("Content-Length", "0")
        self.end_headers()

    def _mic(self) -> None:
        q = mic.subscribe()
        self.close_connection = True
        try:
            self.send_response(200)
            self.send_header("Content-Type", "application/octet-stream")
            self.send_header("Connection", "close")
            self.end_headers()
            while True:
                chunk = q.get(timeout=5.0)
                if not chunk:
                    break
                self.wfile.write(chunk)
        except (queue.Empty, BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            mic.unsubscribe(q)


def main() -> None:
    global CARD, CARD_NAME, AWAKE_GOVERNOR
    logging.basicConfig(level=logging.INFO, format="%(levelname)s %(message)s")
    CARD, CARD_NAME = find_card()
    log.info("codec: card %s (%s)", CARD, CARD_NAME)
    if os.path.exists(PRESET):
        # --no-ucm: this board has no use-case profile, and without it alsactl
        # complains first. Exit 99 just means "no init profile" -- the preset
        # itself was applied.
        restored = subprocess.run(["/usr/sbin/alsactl", "--no-ucm", "--file", PRESET,
                                   "restore", CARD], capture_output=True, text=True)
        log.info("mixer preset %s: %s", os.path.basename(PRESET),
                 "ok" if restored.returncode in (0, 99) else restored.stderr.strip()[:200])
    log.info("speaker volume %d%%", set_volume(load_volume(), save=False))
    # Voice commands: the preset's mic amp (+24 dB) left speech only ~7 dB
    # above the hiss and Vosk heard nothing; +36 dB with the ADC's high-pass
    # filter (cuts rumble) made "what can you see" come through (2026-11-11).
    for control, value in (("Mic 2 Volume", "7"), ("ADC HPF Switch", "on")):
        subprocess.run(["amixer", "-q", "-c", CARD, "cset", f"name={control}", value],
                       capture_output=True)
    AWAKE_GOVERNOR = read_governor() if read_governor() != "powersave" else "ondemand"
    server = ThreadingHTTPServer((HOST, PORT), Handler)
    server.daemon_threads = True
    log.info("listening on %s:%d", HOST, PORT)
    server.serve_forever()


if __name__ == "__main__":
    main()
