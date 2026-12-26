# WALL-E 2.0 on ROS 2 Jazzy

WALL-E 2.0: the original firmware (Raspberry Pi OS Trixie; removed from the repo
2026-12-26, still in git history) migrated to
ROS 2 Jazzy on Ubuntu 24.04. Same robot: Pi 4, Adeept Robot HAT V3, Hiwonder
Ackermann chassis, RPLIDAR C1. Same web console, same command names.

The migration notes (which numbers carried over from the old firmware, which
were measured again) are in git history: `oldfirmware/docs/ros2-migration.md`
(the folder was removed 2026-12-26).

## Setup

**Fresh Pi and ESP32, start to finish: [docs/INSTALL.md](docs/INSTALL.md)**
(parts, wiring, install, flashing, calibration, troubleshooting). In short:

```bash
git clone --recurse-submodules https://github.com/adhossain/wall-e2.0.git ~/wall-e
~/wall-e/ros2_ws/camera/setup_camera.sh                  # ROS 2 Jazzy + Pi libcamera fork
~/wall-e/ros2_ws/src/walle_bringup/scripts/setup_pi.sh   # everything else, incl. ESP32 toolchain
sudo reboot
~/wall-e/firmware/esp32/esp.sh flash walle               # ESP32 on USB
journalctl -u walle -f
```

Console: `https://<pi>:5000` (plain `http://` redirects). By hand instead of
the service:

```bash
source /opt/ros/jazzy/setup.bash && source install/setup.bash
ros2 launch walle_bringup robot.launch.py            # lidar_driver:=rplidar, web:=false, ...
```

The camera runs as its own service, `wall-e-camera.service`
(`ros2 launch walle_bringup camera.launch.py`, camera_ros built in this
workspace from the `src/camera_ros` submodule), so video survives robot
restarts. The robot launch uses its stream and does not start a second
camera_ros (`start_camera:=false`, the default). Do NOT `apt install
ros-jazzy-camera-ros`: it brings ros-jazzy-libcamera, whose upstream
libcamera.so.0.7 shadows the Pi fork and crashes camera_ros on start-up.

## Packages

| Package | What |
|---|---|
| `walle_interfaces` | `DriveCommand`, `GimbalCommand`, `CliffState` |
| `walle_hardware` | one node per device, plus the drivers ported from `hal/`; `esp32` owns the ESP32 sensor board link |
| `walle_behaviors` | `behaviours` (avoid / keepDistance / steady), `vision` (camera modes, night vision), `scan_filter` (lidar self mask) |
| `walle_web` | the old control pages and `/api`, bridged onto ROS; audio, Wi-Fi, `:8888` protocol, mapping |
| `walle_bringup` | launch file, `config/walle.yaml`, URDF, systemd unit, setup script, netplan |
| `walle_tools` | `lidar_mask`, `cliff_cal`, `imu_level`, `sensor_watch` |

Every tunable from `config.py` is in `walle_bringup/config/walle.yaml`,
marked MEASURED or REDO. Values measured on the robot (from the UI or the
tools) go to `~/.walle/calibration.json` and override the YAML at start-up.
The old `~/.rasptank/calibration.json` is deliberately not read.

## The single choke point

Every path that moves the car ends in the **base node** (`walle_hardware/base_node.py`):

```
web UI ─┐
IR      ├─► /cmd_drive (DriveCommand: throttle %, steer fraction) ─┐
behaviours, line-follow ─┘                                         ├─► base: cliff guard ─► sonar+lidar guard ─► [stall guard] ─► motors/servo
nav2 / teleop ──────────► /cmd_vel (Twist: m/s, rad/s) ────────────┘
```

The guards are re-checked on every control tick (50 Hz) and on every cliff
reading (~80 Hz), not only when a command arrives. Commands must keep
coming: the base brakes and centres after 0.5 s without one, so a crashed
bridge or behaviour stops the car.

## Topics

| Topic | Type | From |
|---|---|---|
| `/odom` + TF `odom→base_link` | nav_msgs/Odometry | base (encoders for distance, gyro for heading) |
| `/joint_states` | sensor_msgs/JointState | base (rear wheels), gimbal (pan/tilt) |
| `/imu/data` | sensor_msgs/Imu | imu (already in body axes: +z yaw = left) |
| `/battery` | sensor_msgs/BatteryState | power |
| `/cliff/state` | walle_interfaces/CliffState | power |
| `/range/front`, `/range/rear`, `/range/head` | sensor_msgs/Range (+inf no echo, NaN fault) | esp32 (VL53L1X ToFs) |
| `/esp32/encoders`, `/esp32/cliff_v`, `/esp32/analog` | std_msgs arrays | esp32 → base, power |
| `/scan` → `/scan_filtered` | sensor_msgs/LaserScan | lidar → scan_filter |
| `/camera/image_raw` → `/vision/image/compressed` | Image → JPEG | camera_ros → vision |
| `/<node>/status` | std_msgs/String JSON | every node (what the console shows) |
| `/diagnostics` | diagnostic_msgs | every node |

## Old firmware → ROS 2

| Old | New |
|---|---|
| `hal/motors.py`, `steering.py`, `encoders.py`, `odometry.py`, `drive.py` | `base` node |
| `hal/cliff.py`, `adc.py` | `power` node (the cliff *latch* moved to `base`: it needs the encoders) |
| `hal/imu.py` | `imu` node |
| `hal/gpio_devices.py` | `sonar`, `buzzer` nodes (gpiozero replaced by lgpio) |
| `hal/servos.py` | `gimbal` node |
| `hal/lidar.py` | `lidar` node (same C1 driver) or `rplidar_ros` |
| `hal/leds.py`, `oled.py`, `ir.py` | `leds`, `oled`, `ir_remote` nodes |
| `behaviours.py` | `behaviours` node |
| `vision/camera.py`, `nightvision.py` | `vision` node (frames from camera_ros) |
| `robot.py`, `server.py`, `ws_compat.py`, `wifi.py`, `hal/audio.py` | `web` node |
| `mapping/recorder.py` (JSONL) | rosbag2 (MCAP), started from the same Mapping panel |
| `config.py` | `config/walle.yaml` + URDF |
| `rasptank.service` | `walle.service` |
| `tools/lidar_mask.py`, `cliff_cal.py` | `walle_tools` (read topics, no need to stop the robot) |
| `tools/cliff_live`, `sonar_check`, `enc_watch` | `ros2 run walle_tools sensor_watch` |
| `tools/selftest.py`, `sensor_check.py` | `/api/health`, `/diagnostics` |
| `tools/steer_cal.py` | web UI: Drive > Calibrate steering |
| `tools/ir_learn.py` | web UI: IR remote panel |

Not ported, because the drivetrain did not move and the doc says carry the
numbers over: `encoder_cal.py`, `speed_cal.py`, `drift_cal.py`,
`gyro_cal.py`, `motor_diag.py`. They are in git history (`oldfirmware/`) if needed.

## Sleep mode (saving power when idle)

After `power.idle_timeout_s` (default 5 min) with no commands, no autonomy,
no manual driving and no map recording -- or from the **Sleep** button in
the console header -- the web bridge publishes `sleep` on
`/walle/power_mode` and every node pauses what it does not need:

| Stays on | Paused |
|---|---|
| Wi-Fi, web console, `:8888` protocol | camera (~1 fps, nothing relayed) and lidar (motor stopped) |
| IR receiver (interrupt-driven, costs nothing) | sonars, cliff sampling, IMU |
| battery (every 10 s), pack current (every 2 s) | LEDs, OLED |
| camera gimbal holds its pose | steering servo (goes limp), control loop |

The CPU governor drops to `powersave` (600 MHz). Any command from the
console, the IR remote, the `:8888` client or `/cmd_vel` wakes everything;
drive commands are refused for the second or two until the sensors are
fresh again. Measured: awake ~70% CPU at 1.5 GHz, asleep ~40% at 600 MHz --
under a quarter of the CPU work -- with the lidar motor stopped and the
camera paused. camera_ros has no off switch, so "paused" is its slowest
frame rate (~1 fps); `power.pause_camera: false` keeps live video at
`sleep_camera_fps` instead.

The governor switch needs `/etc/tmpfiles.d/walle-cpufreq.conf`
(installed by `setup_pi.sh`); without it sleep still works and the console
says the governor was left alone.

## Follow & drive

**Autonomy → Follow & drive**, then tap something in the video. Where the
tap lands decides what is followed: inside a detected face it is a face,
inside a detected person a person, anywhere else a plain object. The
gimbal keeps it centred; the car steers toward where the camera points and
drives to hold the distance it was at when tapped -- walk away and it
follows, step closer and it backs off (reverse uses the opposite lock so
the nose swings toward you). **Look only** tracks without driving;
**Clear** drops the target.

How it works (`walle_behaviors/follow.py`, run by the vision node):

- Tracking is grayscale KCF on a frame shrunk until the target is ~64 px
  (~20 ms). CSRT costs ~200 ms a frame on this Pi.
- Distance: the face detector, the people detector or a template match
  re-measures the target's size every 0.3-1 s. For people and faces the
  lidar at the target's bearing is used instead when it agrees with the
  size estimate (it scans at leg height).
- A colour histogram taken at the tap rejects tracker drift and picks the
  right person when re-acquiring. Lost: the car stops at once and the
  whole frame is searched every 0.5 s.
- The gimbal aims from its angle *when the frame was captured* (frames
  arrive ~150-400 ms late), so stale frames cannot wind it up.
- Every drive command goes through the base node: cliff, sonar, lidar and
  stall guards all still apply.

Tunables are `vision.follow.*` in `walle.yaml`. `hfov_deg: 145` is the
measured field of view of the wide IR lens (~4.4 px/deg at 640 px).

## Claude mode

**Autonomy → Claude mode**, then type (or press **Mic** and speak, English
or বাংলা) what you want: "look left and tell me what you see", "drive to
the black box", "explore the room for 30 seconds". Claude works out the
steps and calls the robot's tools; the transcript shows each step.
**Stop** (or End autonomy, or any drive control) takes over at once;
**New chat** forgets the conversation.

How it works:

- `walle_web/claude_mode.py` runs Claude Code headless (`claude -p`) with
  one MCP server and no built-in tools, so it can use the robot but cannot
  run commands or touch files. Claude Code must be installed and logged in
  for the service user; the binary is found on PATH, in `~/.local/bin` or
  in the VS Code extension (`claude.command` overrides).
- `walle_web/walle_mcp.py` is that MCP server (stdlib only): `get_status`,
  `get_surroundings`, `look` (turns the head, returns a photo), `drive`
  (a measured distance on a fixed steering), `explore` (the Avoid mode for
  N seconds), `follow` (starts the vision node's followDrive on a point in
  the picture, so following runs at ~12 fps on the robot, not one Claude
  round trip per step), `stop`, `say` (espeak-ng, English or Bangla), `remember`
  (notes in `~/.walle/claude/memory.md`, fed back into its instructions),
  and for the HuskyLens on the head: `who_is_there` (faces/objects with
  learned names, bearing from the nose, head ToF distance), `husky_mode`,
  `learn_face` (names whoever is in the middle of its picture), `track`
  (the gimbal keeps a name, id or the middle object centred, so the head ToF
  ranges it); for the HLK-LD2450 human radar on the body: `find_people`
  (each person's distance and bearing; it can turn the head to each one so
  the HuskyLens names them), and radar people in `who_is_there` and
  `get_surroundings`; plus `lights` and `go_to_sleep` (after the current answer).
  `drive` and `explore` refuse while a person has the movement guards off.
- `walle_web/skills.py` does the work in the bridge. `get_surroundings`
  sweeps the body along each steering arc with the lidar guard's own check,
  so Claude sees the same clear distances the guard will enforce. Drives
  are capped (100 cm, 50 % throttle) and end on the distance, a base-node
  refusal (reported back with its reason), no progress for 2 s, or a person
  taking over.

Settings are `web.claude.*` in `walle.yaml`; `model: sonnet` answers a
typical request in 15-20 s.

**Voice.** WALL-E speaks with Piper (offline neural voices in
`~/.local/share/piper`): `en_US-lessac` for English and `bn_BD-google`
speaker 12 for Bangla (`web.tts.*`; espeak-ng is the fallback). The old
2023 Piper binary cannot read the Bangla voice's diphthong entries, so
they are removed from its `.onnx.json` (original kept as `.orig`).

**"Hey WALL-E".** While Claude mode is on, `walle_web/listener.py` listens
on the robot's own mic (the Codec Zero sound board on the Pi 4's I2S pins) with Vosk
(`~/.local/share/vosk`, English small model). Say "Hey WALL-E", wait for
the beep, then say the request; the pause at the end sends it to Claude.
It is deaf while WALL-E talks or works. Vosk only catches the wake phrase:
the request itself is written down by Google Gemini (`walle_web/stt.py`),
which understands English, Bangla and the two mixed. Put the API key (free
from Google AI Studio) in `~/.walle/gemini_key` (one line, `chmod 600`; the
backup skips it). Without a key or internet it falls back to Vosk, English
only. Health check: "Voice to text". Settings: `web.voice.*` (`stt`,
`gemini_model`, `gemini_backup_model`: asked too if the first is slow).

## Calibration: redo everything positional

In this order, with the stack running:

1. **Steering** (centre, both lock pulses): web UI > Calibrate steering > Save.
   Then measure both lock angles from the turning circle
   (`atan(wheelbase / radius)` at the rear-axle centre) and put them in
   `walle.yaml` (`steering.left_lock_deg`, `right_lock_deg`).
2. **IMU**: `ros2 run walle_tools imu_level`. It checks the yaw sign (turn
   left by hand: it must read positive) and saves the level offsets.
   **Do this before trusting odometry.**
3. **Lidar pose**: measure x, y and height of the scan centre from the rear
   axle centre; put them in `urdf/walle.urdf` (`laser_joint`). Forward offset
   is the joint's yaw: put a wall dead ahead and check the `/lidar` page.
4. **Lidar self mask**: `ros2 run walle_tools lidar_mask`, in clear space,
   sweeping the gimbal. Until then everything within 0.22 m is masked.
5. **Cliff threshold**: `ros2 run walle_tools cliff_cal`, on a charged pack,
   over every floor and a real edge.
6. **Sonar** heights and positions: URDF `front_sonar_joint`, `rear_sonar_joint`.
   Add the bumper setback to `collision.min_cm`.
7. **Lidar-to-bumper overhangs**: `lidar_guard.front_overhang_m`, `rear_overhang_m`.

Restart after each saved value: `sudo systemctl restart walle`.

## What behaves differently

- **Cliff sensor removed?** Set both `power.cliff.enabled: false` and
  `base.cliff.guard: false`. With only the first, the base sees a silent
  sensor and refuses forward, which is the safe failure.
- **Guards act continuously**, on every source including `/cmd_vel`. Before,
  the robot loop re-checked only manual forward driving.
- **IMU**: a full mounting rotation (`mount_rpy_deg`, default upside down)
  replaces `IMU_GYRO_SIGN`, so all three axes are in body frame.
- **Odometry without an IMU** falls back to steering kinematics and says so
  (`heading_source`) instead of switching off.
- **Stall detection** runs in the base for every mode, not just avoid.
  `stall.guard: true` makes it refuse that direction until you reverse.
- **IR remote**: holding a drive button no longer times out after 1.5 s.
- **Line following** stops when the line is lost (it used to ask for a spin,
  which the car refused anyway).
- **Scripted `{"title":"drive"}`** clients must resend at least every 0.5 s.
- **Map downloads** are zipped rosbags. Replay into slam_toolbox on the
  laptop with `ros2 bag play` (T-011).

## Known gaps

- **Wi-Fi fallback AP** needs NetworkManager (`nmcli`). Ubuntu server uses
  netplan/networkd, so the panel reports it unavailable.
- **Heading hold** is ported but OFF: at 50 Hz one PCA9685 step is coarser
  than the drift it would correct (doc §2). Fix the alignment first (T-093p).
- **Not yet run against the hardware.** Every node has been launched on this
  Pi and fails soft without its drivers; the web console, video and command
  path were tested end to end. First drive: car on blocks, check `sensor_watch`.

## Tests

```bash
python3 -m pytest src/walle_hardware/test      # steering, guards, encoders, IR, lidar parser, ...
python3 -m pytest src/walle_behaviors/test     # follow & drive: control maths, tracking
```
