#!/usr/bin/env python3
"""
RaspTank2 firmware update: lidar driver, odometry, mapping-run recorder.

Run on the Pi, from the folder this file is in:

    sudo systemctl stop rasptank
    python3 apply.py ~/rasptank2-trixie
    sudo systemctl start rasptank

What it does
  1. Copies in new files (nothing existing is overwritten by these):
       rasptank/hal/lidar.py        RPLIDAR C1 driver
       rasptank/hal/odometry.py     encoders for distance + gyro for heading
       rasptank/mapping/            mapping-run recorder (task T-010)
       rasptank/ui/lidar.html       the /lidar page
  2. Patches four existing files in place, adding blocks at known anchors:
       rasptank/config.py, rasptank/robot.py, rasptank/server.py,
       rasptank/ui/index.html
     Every patch is checked before anything is written. If any anchor is
     missing -- say you have edited a file in a way this doesn't expect --
     nothing at all is changed and it tells you which one.
  3. Keeps a backup of each patched file as <name>.before-mapping
  4. Refuses to run twice (detects the lidar block already present).

Undo: copy the .before-mapping files back and delete the new files listed above.
"""

import json
import py_compile
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
BLOCKS = json.loads('{"cfg": "\\n# --------------------------------------------------------------------------\\n# Lidar (RPLIDAR C1 on USB)\\n# --------------------------------------------------------------------------\\nLIDAR_ENABLED = True\\nLIDAR_PORT = \\"\\"                  # blank: first /dev/serial/by-id or /dev/ttyUSB*\\n# Task T-004. The lidar-frame angle (clockwise, C1\'s own zero mark) that points\\n# at robot forward -- read it off the Forward offset slider on the /lidar page.\\nLIDAR_FORWARD_OFFSET_DEG = 0.0\\nLIDAR_X_M = 0.0                  # lidar ahead of the midpoint between the tracks\\nLIDAR_Y_M = 0.0                  # lidar left of that midpoint\\nLIDAR_HEIGHT_M = 0.15            # scan plane above the floor\\nLIDAR_SELF_M = 0.15              # nearer than this is the robot\'s own mast/wiring\\nLIDAR_MAX_RANGE_M = 12.0         # C1 spec: 12 m on white, ~6 m on black\\nLIDAR_STALE_S = 0.5\\nLIDAR_BLIND_WINDOW = 20          # rotations (~2 s) used to judge blind sectors\\n\\n# --------------------------------------------------------------------------\\n# Odometry: encoders for distance, gyro for heading\\n# --------------------------------------------------------------------------\\n# Tracks skid when turning and this chassis also has a misaligned track that\\n# the encoders cannot see, so heading comes from the gyro, not the encoders.\\nODOM_RATE_HZ = 50.0\\nODOM_GYRO_SIGN = 1.0             # +gyro Z = left turn on this robot (confirmed)\\nODOM_GYRO_DEADBAND = 0.3         # deg/s; measured bias is ~0.02 at rest\\nODOM_HISTORY_S = 5.0             # kept so a scan can be placed at its own time\\n\\n# --------------------------------------------------------------------------\\n# Mapping run recorder (task T-010)\\n# --------------------------------------------------------------------------\\nMAPS_DIR = \\"~/.rasptank/maps\\"\\nMAP_ODOM_HZ = 20.0\\nMAP_TILT_LIMIT_DEG = 2.0         # scans beyond this are flagged (task T-006)\\nMAP_MIN_FREE_MB = 200            # refuse to start, or stop, below this\\n", "srv": "@app.route(\\"/lidar\\")\\ndef lidar_page():\\n    return send_from_directory(UI_DIR, \\"lidar.html\\")\\n\\n\\n@app.route(\\"/api/lidar/scan\\")\\ndef api_lidar_scan():\\n    return jsonify(robot().lidar.view())\\n\\n\\n@app.route(\\"/api/maps\\")\\ndef api_maps():\\n    from .mapping.recorder import list_runs\\n    return jsonify({\\"runs\\": list_runs(), \\"recorder\\": robot().mapper.status()})\\n\\n\\n@app.route(\\"/api/maps/<name>/log.jsonl\\")\\ndef api_map_download(name: str):\\n    \\"\\"\\"Download a recorded run. The name is checked against the list of\\n    runs rather than trusted, so it can\'t walk out of the maps folder.\\"\\"\\"\\n    from .mapping.recorder import MAPS_DIR, list_runs\\n    if name not in {run[\\"name\\"] for run in list_runs()}:\\n        return jsonify({\\"error\\": \\"no such run\\"}), 404\\n    return send_from_directory(MAPS_DIR / name, \\"log.jsonl\\", as_attachment=True,\\n                               download_name=f\\"tank-map-{name}.jsonl\\")\\n\\n\\n", "ui_bay": "    <div class=\\"bay\\">\\n      <h2>Mapping</h2>\\n      <div class=\\"body\\">\\n        <p class=\\"note\\" style=\\"margin-top:0\\" id=\\"mapLidar\\">Lidar: checking\\u2026</p>\\n        <div class=\\"row\\">\\n          <a href=\\"/lidar\\" target=\\"_blank\\" style=\\"flex:1 1 auto\\"><button style=\\"width:100%\\">Open lidar view</button></a>\\n        </div>\\n        <div class=\\"row\\" style=\\"margin-top:7px\\">\\n          <button data-tap=\\"mapRecordStart\\">Start recording</button>\\n          <button class=\\"danger\\" data-tap=\\"mapRecordStop\\">Stop recording</button>\\n        </div>\\n        <p class=\\"note\\" id=\\"mapState\\">Not recording.</p>\\n        <p class=\\"note\\" style=\\"margin-top:4px\\">Drive slowly through every room, pause at doorways, and finish where you started.</p>\\n        <div id=\\"mapRuns\\" class=\\"note\\"></div>\\n      </div>\\n    </div>\\n\\n", "ui_js": "\\n/* ---- mapping panel -------------------------------------------------- */\\nasync function refreshMapping() {\\n  try {\\n    const [t, m] = await Promise.all([\\n      fetch(\\"/api/telemetry\\").then((r) => r.json()),\\n      fetch(\\"/api/maps\\").then((r) => r.json()),\\n    ]);\\n    const l = t.lidar || {};\\n    document.getElementById(\\"mapLidar\\").textContent = l.available\\n      ? `Lidar: ${l.rate_hz} Hz, ${l.points} points per turn`\\n      : `Lidar: ${l.fault || \\"not available\\"}`;\\n    const rec = m.recorder || {};\\n    let text = \\"Not recording.\\";\\n    if (rec.recording) {\\n      text = `Recording ${rec.file}: ${Math.round(rec.seconds)} s, ${rec.scans} scans, ${rec.mb} MB`;\\n      if (rec.gaps) text += `, ${rec.gaps} missed`;\\n      if (rec.tilted) text += `, ${rec.tilted} tilted`;\\n    } else if (rec.error) {\\n      text = rec.error;\\n    }\\n    document.getElementById(\\"mapState\\").textContent = text;\\n    const runs = m.runs || [];\\n    const box = document.getElementById(\\"mapRuns\\");\\n    box.textContent = \\"\\";\\n    runs.slice(0, 5).forEach((run) => {\\n      const a = document.createElement(\\"a\\");\\n      a.href = `/api/maps/${encodeURIComponent(run.name)}/log.jsonl`;\\n      a.textContent = `Download ${run.name} (${run.mb} MB)`;\\n      a.style.display = \\"block\\";\\n      box.appendChild(a);\\n    });\\n  } catch (err) { /* robot unreachable; the main link indicator already says so */ }\\n}\\nrefreshMapping();\\nsetInterval(refreshMapping, 2000);\\n\\n"}')
NEW_FILES = ["rasptank/hal/lidar.py", "rasptank/hal/odometry.py",
             "rasptank/mapping/__init__.py", "rasptank/mapping/recorder.py",
             "rasptank/ui/lidar.html"]


class PatchError(Exception):
    pass


def insert_after(text, anchor, block, label):
    if text.count(anchor) != 1:
        raise PatchError(f"{label}: expected the anchor once, found it {text.count(anchor)} times:\n    {anchor.strip()[:70]}")
    return text.replace(anchor, anchor + block)


def insert_before(text, anchor, block, label):
    if text.count(anchor) != 1:
        raise PatchError(f"{label}: expected the anchor once, found it {text.count(anchor)} times:\n    {anchor.strip()[:70]}")
    return text.replace(anchor, block + anchor)


def replace_once(text, old, new, label):
    if text.count(old) != 1:
        raise PatchError(f"{label}: expected this once, found it {text.count(old)} times:\n    {old.strip()[:70]}")
    return text.replace(old, new)


def patch_config(text):
    return insert_after(text, "ENCODER_SPEED_WINDOW_S = 0.25\n", BLOCKS["cfg"], "config.py")


def patch_robot(text):
    label = "robot.py"
    text = insert_after(text, "from . import behaviours, config, nightvision, wifi\n",
                        "from .mapping import recorder as map_recorder\n", label)
    # add lidar and odometry to the HAL import, whatever its line wrapping
    start = text.find("from .hal import (")
    if start < 0:
        raise PatchError(f"{label}: cannot find 'from .hal import ('")
    end = text.index(")", start)
    names = [n.strip() for n in text[start + len("from .hal import ("):end].replace("\n", " ").split(",") if n.strip()]
    for extra in ("lidar", "odometry"):
        if extra not in names:
            names.append(extra)
    names.sort()
    line = "from .hal import (" + ", ".join(names) + ")"
    wrapped, current = [], "from .hal import ("
    for i, name in enumerate(names):
        piece = name + (", " if i < len(names) - 1 else ")")
        if len(current) + len(piece) > 79:
            wrapped.append(current.rstrip())
            current = "                  "
        current += piece
    wrapped.append(current)
    text = text[:start] + "\n".join(wrapped) + text[end + 1:]
    text = insert_after(text, "        self.cliff = cliff.sensor()\n",
        "        # Navigation sensing. Neither is in the safety loop: the guards in\n"
        "        # motors.tank() never wait on the lidar or odometry.\n"
        "        self.lidar = lidar.device()\n"
        "        self.odometry = odometry.device()\n"
        "        self.mapper = map_recorder.recorder()\n", label)
    text = insert_after(text, '            "cliff": self.cliff.status(),\n',
        '            "lidar": self.lidar.status(),\n'
        '            "odometry": self.odometry.status(),\n'
        '            "mapping": self.mapper.status(),\n', label)
    text = insert_after(text, "            cliff.shutdown()\n",
        "            self.mapper.stop()\n"
        "            lidar.shutdown()\n"
        "            odometry.shutdown()\n", label)
    text = insert_after(text, '    "cliffReset": lambda r: r.cliff.reset(),\n',
        '    # Mapping run (task T-012): record while driving from the web UI.\n'
        '    "mapRecordStart": lambda r: r.mapper.start(),\n'
        '    "mapRecordStop": lambda r: r.mapper.stop(),\n'
        '    "odomReset": lambda r: r.odometry.reset(),\n', label)
    return text


def patch_server(text):
    return insert_before(text, '@app.route("/api/audio/health")', BLOCKS["srv"], "server.py")


def patch_ui(text):
    text = insert_before(text, '    <div class="bay">\n      <h2>Lights and sound</h2>', BLOCKS["ui_bay"], "index.html")
    return insert_before(text, 'window.addEventListener("beforeunload"', BLOCKS["ui_js"], "index.html")


PATCHES = [("rasptank/config.py", patch_config), ("rasptank/robot.py", patch_robot),
           ("rasptank/server.py", patch_server), ("rasptank/ui/index.html", patch_ui)]


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: python3 apply.py ~/rasptank2-trixie")
    root = Path(sys.argv[1]).expanduser().resolve()
    if not (root / "rasptank" / "robot.py").exists():
        sys.exit(f"{root} does not look like the firmware folder (no rasptank/robot.py)")
    if "LIDAR_ENABLED" in (root / "rasptank/config.py").read_text():
        sys.exit("already applied: config.py has LIDAR_ENABLED. Nothing changed.")
    for rel in NEW_FILES:
        if not (HERE / rel).exists():
            sys.exit(f"missing from the update folder: {rel}")

    # 1. compute every patch in memory first
    patched = {}
    try:
        for rel, fn in PATCHES:
            patched[rel] = fn((root / rel).read_text())
    except PatchError as exc:
        sys.exit(f"NOT APPLIED -- nothing was changed.\n{exc}\n"
                 "Send this message and the file named above to Claude.")

    # 2. compile-check the patched Python before touching disk
    tmp = HERE / ".check"
    tmp.mkdir(exist_ok=True)
    for rel, text in patched.items():
        if rel.endswith(".py"):
            probe = tmp / Path(rel).name
            probe.write_text(text)
            try:
                py_compile.compile(str(probe), doraise=True)
            except py_compile.PyCompileError as exc:
                shutil.rmtree(tmp, ignore_errors=True)
                sys.exit(f"NOT APPLIED -- patched {rel} would not compile:\n{exc}")
    shutil.rmtree(tmp, ignore_errors=True)

    # 3. write: backups, new files, patched files
    for rel in patched:
        shutil.copy2(root / rel, root / (rel + ".before-mapping"))
    for rel in NEW_FILES:
        dest = root / rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(HERE / rel, dest)
    for rel, text in patched.items():
        (root / rel).write_text(text)

    print("Applied.")
    print("  new:      " + "\n            ".join(NEW_FILES))
    print("  patched:  " + ", ".join(rel for rel, _ in PATCHES) + "  (backups: *.before-mapping)")
    print("\nNext:")
    print("  sudo apt install python3-serial      # if not already installed")
    print("  sudo systemctl start rasptank")
    print("  then open https://<pi-ip>:5000/lidar")


if __name__ == "__main__":
    main()
