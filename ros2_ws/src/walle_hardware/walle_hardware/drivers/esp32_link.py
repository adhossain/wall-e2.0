"""
The serial link to the ESP32 sensor board (firmware/esp32/walle).

Every frame is one text line, NMEA style:  $<type>,<fields...>*<XOR checksum>\\n
The checksum is the XOR of every character between '$' and '*', in hex.

ESP32 -> Pi
    $S,<ms>,<encL>,<encR>,<cliff_mV>     100 Hz: encoder counts (cumulative, forward
                                          counts up) and the newest cliff reading
    $T,<id>,<mm>,<status>                 each ToF reading: h head, f front, r rear;
                                          VL53L1X range status, 254 = read timeout
    $A,<a0_mV>,<a1_mV>,<a3_mV>            4 Hz: ADS1115 pin voltages, before dividers
    $P,<shunt_uV>,<bus_mV>                10 Hz: INA219 in the charger line (fw 4): shunt
                                          voltage (+ = into the battery) and the voltage at VIN-
    $I,<fw>,<uptime_s>,<flags>,<badL>,<badR>,<rx_bad>[,<tof_restarts>[,<quiet>
        [,<radar_frames>[,<bus2_recoveries>]]]]   (bus2_recoveries fw 13)
                                          1 Hz: flags bits 0 ADS, 1 head ToF, 2 front ToF,
                                          3 rear ToF, 4 OLED, 5 HuskyLens, 6 INA219 (ToF bits: a reading
                                          in the last 1.5 s); tof_restarts from fw 3, quiet fw 7
    $H,<algo>,<frame>,<learned>,<n>[,<k>,<id>,<x>,<y>,<w>,<h>]*n
                                          ~10 Hz (fw 6): HuskyLens results. algo = mode the Pi
                                          last set (-1 none), k b = block (centre x,y, size
                                          w,h), k a = arrow (origin x,y -> target), 320x240

Pi -> ESP32
    $D,<page>,<256 hex chars>             one 128-byte OLED page
    $O,<0|1>                              OLED off / on
    $K,<algo>  $L,<id>  $F  $N,<id>,<name>  HuskyLens: mode, learn, forget all, screen name
    $Z,<0|1>                              quiet mode while the robot sleeps (fw 7): slower
                                          frames; lapses 15 s after the last $Z,1

Pure Python and no ROS, so it is unit-tested on its own (test/test_esp32_link.py).
"""

from __future__ import annotations

import logging
import threading
import time
from dataclasses import dataclass, field

log = logging.getLogger(__name__)

# fw 8: bit 6 "ina219" is the charger INA219 (name kept for older readers)
# fw 13: bit 8 was the PCA9548A mux (removed); now "bus 2 stuck"
FLAG_NAMES = ("ads", "tof_head", "tof_front", "tof_rear", "oled", "huskylens", "ina219",
              "ina219_battery", "bus2_stuck", "ltc2944", "radar", "husky_power")
TOF_IDS = {"h": "head", "f": "front", "r": "rear"}
TOF_TIMEOUT = 254


def checksum(body: str) -> int:
    value = 0
    for ch in body.encode("ascii", "replace"):
        value ^= ch
    return value


def encode(body: str) -> bytes:
    return f"${body}*{checksum(body):02X}\n".encode("ascii")


def decode(line: str) -> list[str] | None:
    """A received line -> its fields (type first), or None if it is not a
    valid frame. Comment lines from the firmware ('# ...') are not frames."""
    line = line.strip()
    if not line.startswith("$"):
        return None
    star = line.rfind("*")
    if star < 0 or len(line) != star + 3:
        return None
    body = line[1:star]
    try:
        if int(line[star + 1:], 16) != checksum(body):
            return None
    except ValueError:
        return None
    return body.split(",")


@dataclass
class Sample:
    """The fast frame, with counts made continuous across ESP32 restarts."""
    ms: int
    left: int
    right: int
    cliff_v: float | None             # front cliff (ADS A2)
    cliff_rear_v: float | None = None  # rear cliff (ADS A1), fw 8


@dataclass
class Info:
    firmware: int = 0
    uptime_s: int = 0
    devices: dict = field(default_factory=dict)
    bad_left: int = 0
    bad_right: int = 0
    rx_bad: int = 0
    tof_restarts: int = 0
    quiet: bool = False
    radar_frames: int = 0
    bus2_recoveries: int = 0


HUSKY_MODES = ("face", "tracking", "objects", "line", "colour", "tag", "classify")


@dataclass
class HuskyObject:
    kind: str                   # "block" or "arrow"
    id: int                     # 0 = seen, not learned
    x: int                      # block: centre; arrow: origin
    y: int
    w: int                      # block: size; arrow: target x, y
    h: int


@dataclass
class Husky:
    algo: int
    frame: int
    learned: int
    objects: list


class Parser:
    """Turns lines into typed events and keeps the encoder counts continuous:
    when the ESP32 restarts its counts start again from zero, so the jump is
    folded into an offset rather than reported as the car teleporting."""

    def __init__(self) -> None:
        self.offset = [0, 0]
        self.raw = None             # last raw counts
        self.last_ms = None
        self.restarts = 0
        self.bad_frames = 0
        self.frames = 0

    def feed(self, line: str):
        """Returns (kind, value) or None. kind: 'sample', 'tof', 'analog', 'info'."""
        fields = decode(line)
        if fields is None:
            if line.strip() and not line.lstrip().startswith("#"):
                self.bad_frames += 1
            return None
        try:
            event = self._event(fields)
        except (ValueError, IndexError):
            self.bad_frames += 1
            return None
        if event is not None:
            self.frames += 1
        return event

    def _event(self, f: list[str]):
        kind = f[0]
        if kind == "S" and len(f) in (5, 6):
            ms, left, right, cliff = int(f[1]), int(f[2]), int(f[3]), int(f[4])
            rear = int(f[5]) if len(f) == 6 else -1
            if self.raw is not None and self.last_ms is not None and ms < self.last_ms:
                # The ESP32 restarted: carry on from where the counts were.
                self.offset[0] += self.raw[0]
                self.offset[1] += self.raw[1]
                self.restarts += 1
            self.raw = (left, right)
            self.last_ms = ms
            return "sample", Sample(ms, left + self.offset[0], right + self.offset[1],
                                    None if cliff < 0 else cliff / 1000.0,
                                    None if rear < 0 else rear / 1000.0)
        if kind == "T" and len(f) == 4 and f[1] in TOF_IDS:
            return "tof", (TOF_IDS[f[1]], int(f[2]), int(f[3]))
        if kind == "A" and len(f) == 4:            # fw <= 7: A0, A1, A3
            volts = [None if int(v) < 0 else int(v) / 1000.0 for v in f[1:]]
            return "analog", {0: volts[0], 1: volts[1], 3: volts[2]}
        if kind == "A" and len(f) == 5:            # fw 8: A0..A3
            return "analog", {ch: None if int(v) < 0 else int(v) / 1000.0
                              for ch, v in enumerate(f[1:])}
        if kind == "P" and len(f) == 3:
            return "charger", (int(f[1]) / 1e6, int(f[2]) / 1000.0)    # shunt V, bus V
        if kind == "B" and len(f) == 4:            # fw 8: battery INA219, raw as wired
            return "battery", (int(f[1]) / 1e6, int(f[2]) / 1000.0, int(f[3]) / 1e6)  # V, V, V*s
        if kind == "C" and len(f) == 6:            # fw 11: LTC2944 gauge, raw registers
            return "gauge", tuple(int(v) for v in f[1:])       # charge, volt, curr, temp, status
        if kind == "R" and len(f) == 10:           # fw 8: LD2450, up to 3 targets
            values = [int(v) for v in f[1:]]
            return "radar", [tuple(values[i:i + 3]) for i in range(0, 9, 3)
                             if values[i] or values[i + 1]]
        if kind == "H" and len(f) >= 5 and len(f) == 5 + 6 * int(f[4]):
            objects = [HuskyObject("block" if f[i] == "b" else "arrow", *map(int, f[i + 1:i + 6]))
                       for i in range(5, len(f), 6)]
            return "husky", Husky(int(f[1]), int(f[2]), int(f[3]), objects)
        if kind == "I" and len(f) in (7, 8, 9, 10, 11):
            flags = int(f[3])
            return "info", Info(int(f[1]), int(f[2]),
                                {name: bool(flags >> bit & 1) for bit, name in enumerate(FLAG_NAMES)},
                                int(f[4]), int(f[5]), int(f[6]), int(f[7]) if len(f) >= 8 else 0,
                                len(f) >= 9 and f[8] == "1", int(f[9]) if len(f) >= 10 else 0,
                                int(f[10]) if len(f) >= 11 else 0)
        return None


def oled_frames(buffer: bytes, previous: bytes | None = None) -> list[bytes]:
    """A 1024-byte page-major framebuffer -> $D frames, only for the pages
    that changed since `previous` (all of them when previous is None)."""
    frames = []
    for page in range(8):
        chunk = buffer[page * 128:(page + 1) * 128]
        if previous is not None and previous[page * 128:(page + 1) * 128] == chunk:
            continue
        frames.append(encode(f"D,{page},{chunk.hex().upper()}"))
    return frames


class Link:
    """Owns the serial port: a reader thread that calls on_event(kind, value)
    for each frame, and write() for frames going the other way. Reopens the
    port if it goes away, or after SILENT_S without a byte: while the ESP32
    is being flashed or held in reset its TX line misbehaves, and the Pi's
    mini UART was seen to stay silent afterwards until the port was reopened."""

    SILENT_S = 3.0

    def __init__(self, port: str, baud: int, on_event) -> None:
        self.port = port
        self.baud = baud
        self.on_event = on_event
        self.parser = Parser()
        self.error = ""
        self.connected = False
        self.last_frame = 0.0
        self.reopens = 0
        self._serial = None
        self._lock = threading.Lock()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="esp32-link", daemon=True)
        self._thread.start()

    def _open(self):
        import serial
        handle = serial.Serial(self.port, self.baud, timeout=0.2, exclusive=True)
        handle.reset_input_buffer()
        return handle

    def _loop(self) -> None:
        buffer = b""
        last_data = time.monotonic()
        while self._running:
            if self._serial is None:
                try:
                    self._serial = self._open()
                    self.connected = True
                    buffer = b""
                    last_data = time.monotonic()
                except Exception as exc:          # noqa: BLE001 -- keep retrying, say why
                    self.connected = False
                    self.error = f"{self.port}: {exc}"
                    time.sleep(2.0)
                    continue
            try:
                chunk = self._serial.read(512)
            except Exception as exc:              # noqa: BLE001
                self.error = f"{self.port}: {exc}"
                self._close()
                continue
            if not chunk:
                if time.monotonic() - last_data > self.SILENT_S:
                    self.error = f"{self.port}: no data for {self.SILENT_S:.0f} s, reopening"
                    self.reopens += 1
                    self._close()
                    time.sleep(0.5)
                continue
            last_data = time.monotonic()
            self.error = ""
            buffer += chunk
            *lines, buffer = buffer.split(b"\n")
            if len(buffer) > 1024:                # no newline in a long while: noise
                buffer = b""
            for raw in lines:
                event = self.parser.feed(raw.decode("ascii", "replace"))
                if event is None:
                    continue
                self.last_frame = time.monotonic()
                try:
                    self.on_event(*event)
                except Exception:                 # noqa: BLE001 -- a bad handler must not kill the link
                    log.exception("esp32 event handler failed")

    def write(self, data: bytes) -> bool:
        with self._lock:
            if self._serial is None:
                return False
            try:
                self._serial.write(data)
                return True
            except Exception as exc:              # noqa: BLE001
                self.error = f"{self.port}: {exc}"
                return False

    def _close(self) -> None:
        with self._lock:
            if self._serial is not None:
                try:
                    self._serial.close()
                except Exception:                 # noqa: BLE001
                    pass
            self._serial = None
            self.connected = False

    def close(self) -> None:
        self._running = False
        self._close()
