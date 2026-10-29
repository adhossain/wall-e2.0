"""
Mapping runs (task T-012): record a drive through the house as a rosbag2.

Replaces the old firmware's JSON-lines recorder. A bag needs no converter:
on the laptop, `ros2 bag play` it into slam_toolbox (T-011) and the map
comes out, with every topic on one clock and the TF tree included -- the
smeared-map problem the JSONL format had to work around by hand.

Recorded: raw and self-masked scans, odometry, TF, IMU, wheel joint states,
cliff and sonar ranges. Everything raw; the laptop decides what to use.
Tilted scans are counted (the recorder's old T-006 check) but not dropped:
the IMU data is in the bag, so the laptop can filter on it.

Run from the web console's Mapping panel: drive slowly through every room,
pause at doorways, and finish where you started.
"""

from __future__ import annotations

import io
import os
import shutil
import signal
import subprocess
import time
import zipfile
from pathlib import Path

from . import config

TOPICS = ["/scan", "/scan_filtered", "/odom", "/tf", "/tf_static", "/imu/data",
          "/joint_states", "/cliff/state", "/range/front", "/range/rear", "/battery"]


def maps_dir() -> Path:
    return Path(os.path.expanduser(str(config.MAPS_DIR)))


def _size_mb(path: Path) -> float:
    total = sum(f.stat().st_size for f in path.rglob("*") if f.is_file()) if path.exists() else 0
    return round(total / 1e6, 1)


def list_runs() -> list[dict]:
    """Recorded runs, newest first."""
    root = maps_dir()
    if not root.exists():
        return []
    return [{"name": folder.name, "mb": _size_mb(folder)}
            for folder in sorted(root.iterdir(), reverse=True)
            if folder.is_dir() and (folder / "metadata.yaml").exists()]


def zip_run(name: str) -> bytes | None:
    """The bag folder as a zip, or None if no such run. The name is checked
    against the list of runs rather than trusted, so it cannot walk out of
    the maps folder."""
    if name not in {run["name"] for run in list_runs()}:
        return None
    folder = maps_dir() / name
    buffer = io.BytesIO()
    with zipfile.ZipFile(buffer, "w", zipfile.ZIP_STORED) as archive:
        for file in sorted(folder.rglob("*")):
            if file.is_file():
                archive.write(file, f"{name}/{file.relative_to(folder)}")
    return buffer.getvalue()


class BagRecorder:
    """`ros2 bag record` in a child process, plus the counters the UI shows."""

    def __init__(self, bridge) -> None:
        self.bridge = bridge
        self.proc: subprocess.Popen | None = None
        self.path: Path | None = None
        self.log_path: Path | None = None
        self.started_at = 0.0
        self.scans = 0
        self.tilted = 0
        self.rotations_at_start = 0
        self.last_error = ""

    @property
    def recording(self) -> bool:
        return self.proc is not None and self.proc.poll() is None

    def note_scan(self, tilted: bool) -> None:
        if self.recording:
            self.scans += 1
            self.tilted += int(tilted)

    def start(self) -> dict:
        if self.recording:
            return {"status": "ok", "message": "already recording", "file": str(self.path)}
        lidar = self.bridge.node_status("lidar")
        odometry = self.bridge.node_status("base").get("odometry", {})
        if not lidar.get("available"):
            return {"status": "error",
                    "message": f"lidar not ready: {lidar.get('fault') or 'no lidar node'}"}
        if not odometry.get("available"):
            return {"status": "error",
                    "message": f"odometry not ready: {odometry.get('fault') or 'no base node'}"}
        root = maps_dir()
        root.mkdir(parents=True, exist_ok=True)
        free_mb = shutil.disk_usage(root).free / 1e6
        if free_mb < config.MAP_MIN_FREE_MB:
            return {"status": "error", "message": f"only {free_mb:.0f} MB free on the SD card"}

        self.bridge.call_trigger("/base/odom_reset")
        name = time.strftime("%Y%m%d-%H%M%S")
        self.path = root / name
        # The log goes to a file, never a pipe: nobody reads a pipe during a
        # long run, and once its buffer fills ros2 bag blocks mid-recording.
        self.log_path = root / f"{name}.log"
        try:
            with open(self.log_path, "wb") as log:
                self.proc = subprocess.Popen(
                    ["ros2", "bag", "record", "--storage", "mcap", "--output", str(self.path),
                     *TOPICS],
                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        except OSError as exc:
            self.proc = None
            self.last_error = f"cannot start ros2 bag: {exc}"
            return {"status": "error", "message": self.last_error}
        self.started_at = time.monotonic()
        self.scans = self.tilted = 0
        self.rotations_at_start = int(lidar.get("rotations", 0))
        self.last_error = ""
        return {"status": "ok", "file": str(self.path)}

    def stop(self) -> dict:
        if not self.recording:
            return {"status": "ok", "message": "not recording"}
        # SIGINT lets rosbag2 close the file cleanly and write metadata.yaml.
        os.killpg(self.proc.pid, signal.SIGINT)
        try:
            self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(self.proc.pid, signal.SIGKILL)
            self.last_error = "ros2 bag did not stop cleanly; the bag may need `ros2 bag reindex`"
        self.proc = None
        return {"status": "ok", "file": str(self.path), "scans": self.scans}

    def check(self) -> None:
        """Called once a second: stop before the SD card fills, and notice
        a recorder that died on its own."""
        if self.proc is not None and self.proc.poll() is not None:
            try:
                lines = self.log_path.read_text(errors="replace").strip().splitlines()
            except OSError:
                lines = []
            self.last_error = f"recorder stopped: {lines[-1] if lines else 'exited'}"
            self.proc = None
        if self.recording and shutil.disk_usage(maps_dir()).free / 1e6 < config.MAP_MIN_FREE_MB:
            self.stop()
            self.last_error = "stopped: SD card nearly full"

    def status(self) -> dict:
        rotations = int(self.bridge.node_status("lidar").get("rotations", 0))
        gaps = max(0, rotations - self.rotations_at_start - self.scans) if self.recording else 0
        return {
            "recording": self.recording,
            "file": self.path.name if self.path else "",
            "seconds": round(time.monotonic() - self.started_at, 1) if self.recording else 0.0,
            "scans": self.scans,
            "gaps": gaps,
            "tilted": self.tilted,
            "mb": _size_mb(self.path) if self.path else 0.0,
            "error": self.last_error,
        }
