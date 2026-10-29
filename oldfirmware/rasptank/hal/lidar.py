"""
RPLIDAR C1 on USB serial.

One thread owns the port, turns the byte stream into complete rotations and
publishes the latest one. Everything else reads it as an instant lookup or
subscribes to a queue that receives every rotation (the map recorder does,
because it must not miss any).

Fails soft like the rest of the HAL: unplugged, wrong port or no permission
leaves `available` False with a reason in `fault`, and the thread keeps
retrying, so plugging the lidar in later brings it up without a restart.

Frames
  Lidar frame: angles in degrees, clockwise seen from above, 0 at the C1's own
  zero mark. That is what the sensor reports.
  Robot frame (ROS convention): x forward, y left, angles counter-clockwise.
  LIDAR_FORWARD_OFFSET_DEG is the lidar-frame angle that points at robot
  forward; LIDAR_X_M / LIDAR_Y_M place the lidar relative to the point midway
  between the tracks. All three come from task T-004.

This is not in the safety loop. Nothing that stops the motors waits on it.
"""

from __future__ import annotations

import glob
import logging
import math
import queue
import threading
import time
from dataclasses import dataclass, field

from .. import config

log = logging.getLogger(__name__)

BAUD = 460800
CMD_STOP = 0x25
CMD_SCAN = 0x20
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52
CMD_MOTOR_SPEED = 0xA8
SCAN_DESCRIPTOR = bytes([0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81])
HEALTH_NAMES = {0: "good", 1: "warning", 2: "error"}


# ---------------------------------------------------------------- parsing
def parse_sample(b) -> tuple[bool, int, float, float] | None:
    """One 5-byte standard-scan sample -> (start, quality, angle_deg, mm).

    The S/!S and C bits are the only framing the protocol has; a sample that
    fails them means the stream is misaligned by some bytes.
    """
    s = b[0] & 0x01
    if s == ((b[0] >> 1) & 0x01) or (b[1] & 0x01) != 1:
        return None
    angle = (((b[1] >> 1) | (b[2] << 7)) / 64.0) % 360.0
    return bool(s), b[0] >> 2, angle, (b[3] | (b[4] << 8)) / 4.0


class SampleParser:
    """Arbitrary byte chunks in, complete rotations out."""

    def __init__(self) -> None:
        self.buffer = bytearray()
        self.current: list[tuple[float, float, int]] = []
        self.started_at = 0.0
        self.resyncs = 0

    def feed(self, data: bytes, now: float) -> list[tuple[float, float, list]]:
        """Returns [(t_start, t_end, [(angle, mm, quality), ...]), ...]."""
        self.buffer.extend(data)
        finished = []
        buf = self.buffer
        i = 0
        while len(buf) - i >= 5:
            sample = parse_sample(buf[i:i + 5])
            if sample is None:
                i += 1
                self.resyncs += 1
                continue
            start, quality, angle, distance = sample
            if start:
                if self.current:
                    finished.append((self.started_at, now, self.current))
                self.current = []
                self.started_at = now
            self.current.append((angle, distance, quality))
            i += 5
        del buf[:i]
        return finished


# ---------------------------------------------------------------- data
@dataclass
class Scan:
    """One full rotation. Ranges in metres, angles in lidar-frame degrees.

    t_start/t_end are time.monotonic() at the first and last chunk of the
    rotation, the same clock the encoders and IMU use. The rotation takes
    about 100 ms, so a point's true time lies between the two.
    """
    seq: int
    t_start: float
    t_end: float
    angles: list[float] = field(default_factory=list)
    ranges: list[float] = field(default_factory=list)
    quality: list[int] = field(default_factory=list)

    def robot_points(self) -> list[tuple[float, float]]:
        """(x forward, y left) in metres, in the robot frame."""
        offset = config.LIDAR_FORWARD_OFFSET_DEG
        ox, oy = config.LIDAR_X_M, config.LIDAR_Y_M
        out = []
        for angle, r in zip(self.angles, self.ranges):
            bearing = math.radians(-(angle - offset))
            out.append((ox + r * math.cos(bearing), oy + r * math.sin(bearing)))
        return out


def robot_bearing_deg(lidar_angle: float) -> float:
    """Lidar-frame angle -> robot bearing, counter-clockwise, -180..180."""
    b = -(lidar_angle - config.LIDAR_FORWARD_OFFSET_DEG)
    return (b + 180.0) % 360.0 - 180.0


# ---------------------------------------------------------------- driver
class Lidar(threading.Thread):
    daemon = True

    def __init__(self) -> None:
        super().__init__(name="lidar")
        self.enabled = bool(getattr(config, "LIDAR_ENABLED", False))
        self.available = False
        self.fault = "not started"
        self.port = ""
        self.info: dict = {}
        self.latest: Scan | None = None
        self.seq = 0
        self.resyncs = 0
        self._stamps: list[float] = []
        self._subscribers: list[queue.Queue] = []
        self._lock = threading.Lock()
        self._running = True
        self._ser = None
        self._coverage: list[list[float]] = []   # recent rotations' angles

    # -- public ------------------------------------------------------------
    @property
    def fresh(self) -> bool:
        latest = self.latest
        return latest is not None and time.monotonic() - latest.t_end < config.LIDAR_STALE_S

    @property
    def rate_hz(self) -> float:
        stamps = list(self._stamps)
        if len(stamps) < 2 or stamps[-1] <= stamps[0]:
            return 0.0
        return (len(stamps) - 1) / (stamps[-1] - stamps[0])

    def subscribe(self, maxsize: int = 100) -> queue.Queue:
        """Every rotation from now on, in order. If the reader falls more
        than `maxsize` rotations behind, the oldest are dropped and counted
        by the caller as gaps (sequence numbers jump)."""
        q: queue.Queue = queue.Queue(maxsize=maxsize)
        with self._lock:
            self._subscribers.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self._lock:
            if q in self._subscribers:
                self._subscribers.remove(q)

    def status(self) -> dict:
        return {
            "enabled": self.enabled,
            "available": self.available,
            "fault": "" if self.available else self.fault,
            "port": self.port,
            "rate_hz": round(self.rate_hz, 1),
            "points": len(self.latest.ranges) if self.latest else 0,
            "fresh": self.fresh,
            "rotations": self.seq,
            "resyncs": self.resyncs,
            "info": self.info,
        }

    @staticmethod
    def self_radius(bearing_deg: float) -> float:
        """How far the robot's own structure reaches at this bearing."""
        mask = config.LIDAR_SELF_MASK
        if not mask:
            return config.LIDAR_SELF_M
        index = int((bearing_deg + 180.0) // config.LIDAR_MASK_STEP_DEG)
        return mask[index % len(mask)]

    def nearest_in_sector(self, centre_deg: float, half_width_deg: float) -> float | None:
        """Nearest return within a bearing window, in metres, or None.

        Bearings are robot-frame, counter-clockwise, 0 straight ahead. Points
        inside LIDAR_SELF_M are the robot's own mast and wiring and are
        skipped -- that radius was checked against the return histogram, see
        config. A stale or missing scan returns None rather than a large
        number, so a caller cannot mistake "not looking" for "clear".
        """
        latest = self.latest
        if latest is None or not self.fresh:
            return None
        best = None
        for angle, r in zip(latest.angles, latest.ranges):
            if r <= 0.0:
                continue
            bearing = robot_bearing_deg(angle)
            if r < self.self_radius(bearing):
                continue
            delta = (bearing - centre_deg + 180.0) % 360.0 - 180.0
            if abs(delta) <= half_width_deg and (best is None or r < best):
                best = r
        return best

    def view(self) -> dict:
        """Everything the /lidar page draws, in one call."""
        latest = self.latest
        self_mm = config.LIDAR_SELF_M * 1000.0
        points = []
        nearest = None
        own = 0
        if latest is not None:
            for a, r, q in zip(latest.angles, latest.ranges, latest.quality):
                mm = r * 1000.0
                points.append([round(a, 2), round(mm), q])
                if mm < self_mm:
                    own += 1
                elif nearest is None or mm < nearest[1]:
                    nearest = (a, mm)
        return {
            "count": self.seq,
            "hz": round(self.rate_hz, 1),
            "points": points,
            "nearest": None if nearest is None else
                {"angle": round(nearest[0], 1), "mm": round(nearest[1])},
            "own_points": own,
            "blind": self._blind_sectors(),
            "self_mm": self_mm,
            "offset": config.LIDAR_FORWARD_OFFSET_DEG,
            "info": {**self.info, "port": self.port},
            "error": "" if self.available else self.fault,
            "resyncs": self.resyncs,
        }

    # -- internals ---------------------------------------------------------
    def _blind_sectors(self) -> list[list[int]]:
        with self._lock:
            rotations = list(self._coverage)
        if not rotations:
            return []
        seen = [False] * 360
        for angles in rotations:
            for a in angles:
                seen[int(a) % 360] = True
        if not any(seen):
            return [[0, 359, 360]]
        blind, start = [], None
        doubled = seen + seen
        for i in range(720):
            if not doubled[i] and start is None:
                start = i
            elif doubled[i] and start is not None:
                if start < 360 and i - start >= 3:
                    blind.append([start % 360, (i - 1) % 360, i - start])
                start = None
        return blind

    def _find_port(self) -> str | None:
        wanted = getattr(config, "LIDAR_PORT", "")
        if wanted:
            return wanted
        for pattern in ("/dev/serial/by-id/*", "/dev/ttyUSB*"):
            found = sorted(glob.glob(pattern))
            if found:
                return found[0]
        return None

    def _send(self, cmd: int, payload: bytes = b"") -> None:
        if payload:
            frame = bytes([0xA5, cmd, len(payload)]) + payload
            checksum = 0
            for byte in frame:
                checksum ^= byte
            self._ser.write(frame + bytes([checksum]))
        else:
            self._ser.write(bytes([0xA5, cmd]))

    def _read_exact(self, n: int, timeout: float) -> bytes:
        deadline = time.monotonic() + timeout
        out = bytearray()
        while len(out) < n and time.monotonic() < deadline:
            out.extend(self._ser.read(n - len(out)))
        return bytes(out)

    def _request(self, cmd: int, length: int) -> bytes | None:
        self._ser.reset_input_buffer()
        self._send(cmd)
        head = self._read_exact(7, 1.0)
        if len(head) < 7 or head[:2] != b"\xA5\x5A":
            return None
        data = self._read_exact(length, 1.0)
        return data if len(data) == length else None

    def _stop_scan(self) -> None:
        try:
            self._send(CMD_STOP)
            time.sleep(0.05)
            self._ser.reset_input_buffer()
        except Exception:
            pass

    def _open(self) -> bool:
        try:
            import serial
        except ImportError:
            self.fault = "pyserial missing: sudo apt install python3-serial"
            return False
        port = self._find_port()
        if not port:
            self.fault = "no lidar found on USB (/dev/ttyUSB*)"
            return False
        try:
            self._ser = serial.Serial(port, BAUD, timeout=0.05)
        except Exception as exc:
            text = str(exc)
            if "Permission denied" in text:
                text += " -- add the service user to the dialout group"
            self.fault = f"cannot open {port}: {text}"
            return False
        try:
            self._ser.dtr = False
        except Exception:
            pass
        self.port = port
        self._stop_scan()
        info = {}
        data = self._request(CMD_GET_INFO, 20)
        if data:
            info["model"] = f"0x{data[0]:02X}"
            info["firmware"] = f"{data[2]}.{data[1]:02d}"
            info["hardware"] = data[3]
            info["serial"] = data[4:].hex().upper()
        data = self._request(CMD_GET_HEALTH, 3)
        if data:
            info["health"] = HEALTH_NAMES.get(data[0], str(data[0]))
            if data[0] == 2:
                self.fault = f"lidar reports a hardware error (code {data[1] | data[2] << 8})"
                self._close()
                return False
        self.info = info
        self._stop_scan()
        self._send(CMD_SCAN)
        head = self._read_exact(7, 2.0)
        if head != SCAN_DESCRIPTOR:
            log.info("lidar: unexpected scan reply %s, syncing on data anyway", head.hex(" "))
        log.info("lidar on %s %s", port, info)
        return True

    def _close(self) -> None:
        if self._ser is not None:
            self._stop_scan()
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None
        self.available = False

    def _publish(self, t_start: float, t_end: float, samples: list) -> None:
        # Points on the robot itself (mast, wiring) are kept here so the
        # viewer can show them; consumers that build maps drop anything
        # nearer than LIDAR_SELF_M.
        maximum = config.LIDAR_MAX_RANGE_M * 1000.0
        scan = Scan(seq=self.seq + 1, t_start=t_start, t_end=t_end)
        for angle, mm, quality in samples:
            if quality <= 0 or mm <= 0 or mm > maximum:
                continue
            scan.angles.append(angle)
            scan.ranges.append(mm / 1000.0)
            scan.quality.append(quality)
        self.seq = scan.seq
        self.latest = scan
        self._stamps.append(t_end)
        if len(self._stamps) > 30:
            self._stamps.pop(0)
        with self._lock:
            self._coverage.append(scan.angles)
            if len(self._coverage) > config.LIDAR_BLIND_WINDOW:
                self._coverage.pop(0)
            subscribers = list(self._subscribers)
        for q in subscribers:
            try:
                q.put_nowait(scan)
            except queue.Full:
                try:
                    q.get_nowait()
                    q.put_nowait(scan)
                except queue.Empty:
                    pass

    def run(self) -> None:
        if not self.enabled:
            self.fault = "disabled in config"
            return
        while self._running:
            if not self._open():
                self._close()
                time.sleep(2.0)
                continue
            parser = SampleParser()
            nudged = False
            last_data = time.monotonic()
            while self._running:
                try:
                    data = self._ser.read(4096)
                except Exception as exc:
                    self.fault = f"lidar disconnected: {exc}"
                    log.warning(self.fault)
                    break
                now = time.monotonic()
                if data:
                    last_data = now
                    for t0, t1, samples in parser.feed(data, now):
                        self._publish(t0, t1, samples)
                        if not self.available:
                            self.available = True
                            self.fault = ""
                    self.resyncs = parser.resyncs
                elif now - last_data > 3.0:
                    if not nudged:
                        log.info("lidar: no data, asking the motor to spin")
                        self._send(CMD_MOTOR_SPEED, (600).to_bytes(2, "little"))
                        time.sleep(1.0)
                        self._stop_scan()
                        self._send(CMD_SCAN)
                        nudged = True
                        last_data = time.monotonic()
                    else:
                        self.fault = "no scan data -- check the USB cable and power"
                        self.available = False
                        break
            self._close()
            if self._running:
                time.sleep(2.0)

    def shutdown(self) -> None:
        self._running = False


_device: Lidar | None = None
_device_lock = threading.Lock()


def device() -> Lidar:
    global _device
    with _device_lock:
        if _device is None:
            item = Lidar()
            item.start()
            _device = item
    return _device


def shutdown() -> None:
    global _device
    with _device_lock:
        if _device is not None:
            _device.shutdown()
            _device = None
