"""
RPLIDAR C1 on USB serial (460800 baud, standard scan mode).

Ported from the old firmware's driver, which is proven on this exact unit.
One thread owns the port and turns the byte stream into complete rotations;
the lidar node turns each rotation into a sensor_msgs/LaserScan.

Fails soft: unplugged, wrong port or no permission leaves `available` False
with a reason in `fault`, and the thread keeps retrying, so plugging the
lidar in later brings it up without a restart.

Angles here are the sensor's own: degrees, CLOCKWISE seen from above, 0 at
the C1's zero mark. The node converts to the ROS convention.
"""

from __future__ import annotations

import glob
import logging
import threading
import time

log = logging.getLogger(__name__)

BAUD = 460800
CMD_STOP = 0x25
CMD_SCAN = 0x20
CMD_GET_INFO = 0x50
CMD_GET_HEALTH = 0x52
CMD_MOTOR_SPEED = 0xA8
SCAN_DESCRIPTOR = bytes([0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81])
HEALTH_NAMES = {0: "good", 1: "warning", 2: "error"}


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


class Lidar(threading.Thread):
    """Calls on_rotation(t_start, t_end, samples) for every full turn.
    Times are time.monotonic()."""

    daemon = True

    def __init__(self, on_rotation, port: str = "") -> None:
        super().__init__(name="lidar")
        self.on_rotation = on_rotation
        self.wanted_port = port
        self.available = False
        self.fault = "not started"
        self.port = ""
        self.info: dict = {}
        self.resyncs = 0
        self._running = True
        self.paused = False
        self._ser = None

    def pause(self) -> None:
        """Stop scanning and the motor (it is most of the lidar's power)."""
        self.paused = True

    def resume(self) -> None:
        self.paused = False

    def _find_port(self) -> str | None:
        if self.wanted_port:
            return self.wanted_port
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
                text += " -- add the user to the dialout group"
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
            if self.paused:
                try:
                    self._send(CMD_MOTOR_SPEED, (0).to_bytes(2, "little"))
                except Exception:
                    pass
            try:
                self._ser.close()
            except Exception:
                pass
        self._ser = None
        self.available = False

    def run(self) -> None:
        while self._running:
            if self.paused:
                self.available = False
                self.fault = "paused (robot asleep)"
                time.sleep(0.5)
                continue
            if not self._open():
                self._close()
                time.sleep(2.0)
                continue
            parser = SampleParser()
            nudged = False
            last_data = time.monotonic()
            while self._running and not self.paused:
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
                        if not self.available:
                            self.available = True
                            self.fault = ""
                        try:
                            self.on_rotation(t0, t1, samples)
                        except Exception as exc:
                            log.warning("lidar consumer failed: %s", exc)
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
            if self._running and not self.paused:
                time.sleep(2.0)

    def shutdown(self) -> None:
        self._running = False
