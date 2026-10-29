"""
Mapping-run recorder (task T-010).

While you drive the house from the web UI, this logs every lidar rotation and
the odometry stream to one JSON-lines file. The laptop turns that file into a
map later (T-011..T-013); nothing here builds a map.

Why a log and not live SLAM on the robot: mapping is done once, it's the job
that benefits most from a proper SLAM package, and the Pi 4 is already busy.

Everything shares one clock, time.monotonic(), because mismatched clocks are
the classic cause of a smeared map.

File layout, one JSON object per line:

  {"k": "meta", ...}              first line: config the laptop needs
  {"k": "odom", "t", "x", "y", "th", "dl", "dr", "gz", "pitch", "roll"}
                                  20 Hz. Fused pose plus the raw inputs, so
                                  the laptop can re-fuse differently
  {"k": "scan", "seq", "t0", "t1", "a", "r", "q", "p0", "p1", "tilt"}
                                  one per rotation. a = lidar-frame degrees,
                                  r = millimetres, p0/p1 = pose [x, y, th] at
                                  the rotation's start and end, tilt = [pitch,
                                  roll] in degrees
  {"k": "end", ...}               last line, with totals

Everything is raw. Scans taken while the chassis is tilted are flagged, not
dropped, and points on the robot itself are kept -- the converter decides.
"""

from __future__ import annotations

import json
import logging
import math
import os
import queue
import shutil
import threading
import time
from pathlib import Path

from .. import config
from ..hal import lidar, odometry

log = logging.getLogger(__name__)

MAPS_DIR = Path(os.path.expanduser(getattr(config, "MAPS_DIR", "~/.rasptank/maps")))


class Recorder:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._thread: threading.Thread | None = None
        self._running = False
        self.path: Path | None = None
        self.started_at = 0.0
        self.scans = 0
        self.gaps = 0
        self.tilted = 0
        self.bytes = 0
        self.last_error = ""

    @property
    def recording(self) -> bool:
        return self._running

    def start(self) -> dict:
        with self._lock:
            if self._running:
                return {"status": "ok", "message": "already recording", "file": str(self.path)}
            scanner = lidar.device()
            odo = odometry.device()
            if not scanner.available:
                return {"status": "error", "message": f"lidar not ready: {scanner.fault}"}
            if not odo.available:
                return {"status": "error", "message": f"odometry not ready: {odo.fault}"}
            MAPS_DIR.mkdir(parents=True, exist_ok=True)
            free_mb = shutil.disk_usage(MAPS_DIR).free / 1e6
            if free_mb < config.MAP_MIN_FREE_MB:
                return {"status": "error", "message": f"only {free_mb:.0f} MB free on the SD card"}

            name = time.strftime("%Y%m%d-%H%M%S")
            folder = MAPS_DIR / name
            folder.mkdir()
            self.path = folder / "log.jsonl"
            self.scans = self.gaps = self.tilted = self.bytes = 0
            self.last_error = ""
            odo.reset()
            self.started_at = time.monotonic()
            self._running = True
            self._thread = threading.Thread(target=self._run, name="map-recorder", daemon=True)
            self._thread.start()
            log.info("map recording started: %s", self.path)
            return {"status": "ok", "file": str(self.path)}

    def stop(self) -> dict:
        with self._lock:
            if not self._running:
                return {"status": "ok", "message": "not recording"}
            self._running = False
            thread = self._thread
        if thread:
            thread.join(timeout=3.0)
        log.info("map recording stopped: %d scans, %d gaps", self.scans, self.gaps)
        return {"status": "ok", "file": str(self.path), "scans": self.scans}

    def status(self) -> dict:
        elapsed = time.monotonic() - self.started_at if self._running else 0.0
        return {
            "recording": self._running,
            "file": self.path.parent.name if self.path else "",
            "seconds": round(elapsed, 1),
            "scans": self.scans,
            "gaps": self.gaps,
            "tilted": self.tilted,
            "mb": round(self.bytes / 1e6, 1),
            "error": self.last_error,
        }

    # -- worker -----------------------------------------------------------
    def _meta(self) -> dict:
        names = ["LIDAR_FORWARD_OFFSET_DEG", "LIDAR_X_M", "LIDAR_Y_M", "LIDAR_HEIGHT_M",
                 "LIDAR_SELF_M", "LIDAR_MAX_RANGE_M", "MAP_TILT_LIMIT_DEG",
                 "ENCODER_COUNTS_PER_M_LEFT", "ENCODER_COUNTS_PER_M_RIGHT",
                 "ENCODER_TRACK_WIDTH_M", "IMU_GYRO_SIGN"]
        return {
            "k": "meta",
            "format": 1,
            "wall_clock": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
            "t": time.monotonic(),
            "lidar": lidar.device().info,
            "config": {n: getattr(config, n, None) for n in names},
            "frames": "lidar angles clockwise from the C1 zero mark; pose x forward, "
                      "y left, theta counter-clockwise radians",
        }

    def _write(self, handle, obj: dict) -> None:
        line = json.dumps(obj, separators=(",", ":")) + "\n"
        handle.write(line)
        self.bytes += len(line)

    def _run(self) -> None:
        scanner = lidar.device()
        odo = odometry.device()
        feed = scanner.subscribe(maxsize=200)
        period = 1.0 / config.MAP_ODOM_HZ
        next_odom = time.monotonic()
        last_seq = None
        last_flush = time.monotonic()
        limit = config.MAP_TILT_LIMIT_DEG
        try:
            with open(self.path, "w", buffering=1 << 16) as handle:
                self._write(handle, self._meta())
                while self._running:
                    now = time.monotonic()
                    if now >= next_odom:
                        x, y, th = odo.pose()
                        self._write(handle, {"k": "odom", "t": round(now, 4),
                                             "x": round(x, 4), "y": round(y, 4),
                                             "th": round(th, 5), **odo.raw()})
                        next_odom += period
                        if next_odom < now:
                            next_odom = now + period
                    try:
                        scan = feed.get(timeout=max(0.0, min(0.05, next_odom - time.monotonic())))
                    except queue.Empty:
                        scan = None
                    if scan is not None:
                        if last_seq is not None and scan.seq != last_seq + 1:
                            self.gaps += scan.seq - last_seq - 1
                        last_seq = scan.seq
                        raw = odo.raw()
                        tilt = [raw["pitch"], raw["roll"]]
                        if None not in tilt and max(abs(tilt[0]), abs(tilt[1])) > limit:
                            self.tilted += 1
                        p0 = odo.pose_at(scan.t_start) or odo.pose()
                        p1 = odo.pose_at(scan.t_end) or odo.pose()
                        self._write(handle, {
                            "k": "scan", "seq": scan.seq,
                            "t0": round(scan.t_start, 4), "t1": round(scan.t_end, 4),
                            "a": [round(a, 2) for a in scan.angles],
                            "r": [round(r * 1000) for r in scan.ranges],
                            "q": scan.quality,
                            "p0": [round(v, 5) for v in p0],
                            "p1": [round(v, 5) for v in p1],
                            "tilt": tilt,
                        })
                        self.scans += 1
                    if time.monotonic() - last_flush > 1.0:
                        handle.flush()
                        os.fsync(handle.fileno())
                        last_flush = time.monotonic()
                        if shutil.disk_usage(self.path.parent).free / 1e6 < config.MAP_MIN_FREE_MB:
                            self.last_error = "stopped: SD card nearly full"
                            log.warning(self.last_error)
                            self._running = False
                self._write(handle, {"k": "end", "t": time.monotonic(), "scans": self.scans,
                                     "gaps": self.gaps, "tilted": self.tilted,
                                     "distance_m": round(odo.distance_m, 2)})
        except Exception as exc:
            self.last_error = f"recorder failed: {exc}"
            log.exception("map recorder failed")
            self._running = False
        finally:
            scanner.unsubscribe(feed)


def list_runs() -> list[dict]:
    """Recorded runs, newest first, for the download list."""
    if not MAPS_DIR.exists():
        return []
    runs = []
    for folder in sorted(MAPS_DIR.iterdir(), reverse=True):
        log_file = folder / "log.jsonl"
        if folder.is_dir() and log_file.exists():
            runs.append({"name": folder.name,
                         "mb": round(log_file.stat().st_size / 1e6, 1)})
    return runs


_recorder: Recorder | None = None
_recorder_lock = threading.Lock()


def recorder() -> Recorder:
    global _recorder
    with _recorder_lock:
        if _recorder is None:
            _recorder = Recorder()
    return _recorder
