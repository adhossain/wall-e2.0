# ROS 2 Jazzy and the Pi camera

How this robot got from a fresh Ubuntu 24.04 to `/camera/image_raw` at 30 fps.
`camera/setup_camera.sh` does all of it; this explains the steps, and the
problems that made each one necessary, for when something breaks or a version
moves.

```bash
cd ~/wall-e/ros2_ws/camera
./setup_camera.sh                              # ROS 2 + libcamera; asks for sudo
../src/walle_bringup/scripts/setup_pi.sh       # builds camera_ros, installs the service
sudo reboot                                    # if either says so
ros2 topic hz /camera/image_raw
```

**Changed 2026-11-08:** camera_ros used to live in a separate workspace
(`~/ros2_ws`, with a `wall_e_bringup` package). It is now a git submodule in
this workspace (`src/camera_ros`), patched and built by `setup_pi.sh`, and
`walle_bringup` holds its launch file, `config/camera.yaml` and the service.
Where this page says `~/ros2_ws` or `wall_e_bringup` below, read
`~/wall-e/ros2_ws` and `walle_bringup`. The full install: `INSTALL.md`.

## What runs

| Hardware | Raspberry Pi 4 Model B, 4 GB; OV5647 camera module on the CSI port |
|---|---|
| OS | Ubuntu 24.04.5 LTS (noble), kernel `linux-raspi` |
| ROS | 2 Jazzy, `ros-jazzy-ros-base` (no desktop) |
| libcamera | Raspberry Pi fork, tag `v0.7.2+rpt20261009`, in `/usr/local` |
| camera_ros | christianrauch/camera_ros at `73bc597`, plus one patch |
| Camera workspace | `~/ros2_ws`: `camera_ros` + `wall_e_bringup` |
| Service | `wall-e-camera.service` → `ros2 launch wall_e_bringup camera.launch.py` |
| Output | `/camera/image_raw` (RGB888 640×480, ~30 Hz, rotated 180°, `frame_id: camera_link`), `/camera/image_raw/compressed` (JPEG q70), `/camera/camera_info` |

Two workspaces, not one:

- `~/ros2_ws` -- camera only. Built once, rarely touched.
- `~/wall-e/ros2_ws` -- the robot (`walle_*`). Reads the camera's topics.

The files for the first live in this repo under `camera/`, which has a
`COLCON_IGNORE` so the robot build skips them. `setup_camera.sh` copies them
into `~/ros2_ws`.

## Steps

### 1. Kernel side: nothing to do

Ubuntu's Pi kernel already loads `ov5647` and `bcm2835_unicam`, and
`camera_auto_detect=1` is in `/boot/firmware/config.txt` by default. Check:

```bash
lsmod | grep -E 'ov5647|unicam'
```

### 2. apt: enable noble-updates

This Pi image's `/etc/apt/sources.list.d/ubuntu.sources` listed only `noble`
and `noble-security`. Installed libraries (`libzstd1`, `liblz4-1`) had come
from a security update, but their `-dev` packages only existed at the older
release version, so installing ROS failed:

```
liblz4-dev : Depends: liblz4-1 (= 1.9.4-1build1) but 1.9.4-1build1.1 is to be installed
E: Unable to correct problems, you have held broken packages.
```

Fix: `Suites: noble noble-updates`, as stock Ubuntu has. The original file is
kept as `ubuntu.sources.bak`.

### 3. ROS 2 Jazzy

The standard install: the `ros2-apt-source` package from
ros-infrastructure, then

```bash
sudo apt install ros-jazzy-ros-base ros-dev-tools \
    ros-jazzy-image-transport-plugins ros-jazzy-camera-info-manager ros-jazzy-cv-bridge v4l-utils
```

`ros-base` rather than `desktop`: the Pi runs headless, and desktop pulls in
RViz, Qt and Gazebo bits for nothing.

### 4. libcamera, from the Raspberry Pi fork

The OV5647 needs the Pi's ISP pipeline (`rpi/vc4`) and the sensor tuning file
(`ov5647.json`). Those come with Raspberry Pi's libcamera fork, so it is built
from source:

```bash
git clone https://github.com/raspberrypi/libcamera.git ~/src/libcamera
cd ~/src/libcamera && git checkout v0.7.2+rpt20261009
meson setup build --buildtype=release -Dprefix=/usr/local \
    -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 -Dv4l2=false -Dgstreamer=disabled -Dtest=false \
    -Dlc-compliance=disabled -Dcam=enabled -Dqcam=disabled -Ddocumentation=disabled -Dpycamera=disabled
ninja -C build -j3          # 20-40 min; -j4 can run out of memory
sudo ninja -C build install && sudo ldconfig
```

Check with `cam -l`: it should list `'ov5647' (/base/soc/i2c0mux/i2c@1/ov5647@36)`.

**Never `apt install ros-jazzy-camera-ros` or `ros-jazzy-libcamera`.** That
libcamera is upstream's, with the same soname (`libcamera.so.0.7`) but a
different ABI. It shadows the fork and camera_ros crashes on start-up.
`setup_camera.sh` stops if it finds it.

### 5. video group

`/dev/media*` and `/dev/video*` are `root:video 660`. The user was not in
`video`, so `cam -l` failed with `Permission denied` and listed no camera.
`sudo usermod -aG video $USER`, then log out and back in (or reboot). Until
then, `sg video -c "..."` runs one command with the group.

### 6. camera_ros

```bash
mkdir -p ~/ros2_ws/src && cd ~/ros2_ws/src
git clone https://github.com/christianrauch/camera_ros.git
git -C camera_ros checkout 73bc59749f453cd2ddc5dc25f49a1dedf4415f13
git -C camera_ros apply ~/wall-e/ros2_ws/camera/camera_ros-libcamera-0.7.patch
cd ~/ros2_ws && rosdep install -y --from-paths src --ignore-src --rosdistro jazzy --skip-keys=libcamera
PKG_CONFIG_PATH=/usr/local/lib/aarch64-linux-gnu/pkgconfig \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="-Wno-error=deprecated-declarations"
```

camera_ros at that commit does not build against libcamera 0.7 as-is:

- **The patch**: libcamera 0.7 removed `libcamera::dynamic_extent` in favour
  of `std::dynamic_extent`. Two lines in `src/ParameterHandler.cpp`.
- **The flag**: camera_ros builds with `-Werror`, and libcamera 0.7 marks
  `libcamera::Span` deprecated (camera_ros still uses it in many places).
  `-Wno-error=deprecated-declarations` keeps those as warnings.

Every rebuild of `~/ros2_ws` needs the same `--cmake-args`. A `git pull` in
`camera_ros` will conflict with the patch; if upstream has fixed it, drop the
patch.

### 7. wall_e_bringup and the service

`camera/wall_e_bringup` is a small package: `config/camera.yaml` (camera 0,
RGB888, 640×480, `frame_id: camera_link`, `orientation: 180` because the
camera is mounted upside down, `jpeg_quality: 70` for the compressed stream
the web console shows) and `launch/camera.launch.py`, which
starts `camera_node` with those parameters and respawns it if it dies.

`camera/systemd/wall-e-camera.service` runs that launch file at boot as your
user with the `video` group. `setup_camera.sh` fills in the user and paths and
installs it at `/etc/systemd/system/`.

While the service runs it owns the camera: a second `camera_node` (or `cam`,
or `start_camera:=true` in `robot.launch.py`) fails because two libcamera
clients cannot share it. Stop the service first:
`sudo systemctl stop wall-e-camera`.

To change resolution or format: edit `camera.yaml` (here, and in
`~/ros2_ws/src/wall_e_bringup`), then

```bash
cd ~/ros2_ws && colcon build --packages-select wall_e_bringup
sudo systemctl restart wall-e-camera
```

## Known noise in the logs

- `Camera calibration file .../ov5647__base_soc_i2c0mux_i2c_1_ov5647_36_640x480.yaml not found`
  -- no intrinsic calibration has been done, so `camera_info` is empty.
  Images are fine; anything needing real geometry (AprilTags, depth, visual
  odometry) is not. Calibrating with `camera_calibration` and a checkerboard
  writes that file.
- `Failed to add device for .../bcm2835-isp/media4, skipping` -- libcamera
  probing a device it does not use. Harmless.

## Troubleshooting

| Symptom | Cause |
|---|---|
| `cam -l` lists nothing, `Permission denied` on `/dev/media*` | not in `video` yet (log out and in) |
| `cam -l` lists nothing, no permission error | ribbon cable, or `ov5647` not loaded (`lsmod`) |
| camera_node crashes at start-up | upstream libcamera installed (`dpkg -l \| grep ros-jazzy-libcamera`) |
| `Failed to acquire camera` / device busy | `wall-e-camera.service` (or another client) already owns it |
| `‘dynamic_extent’ is not a member of ‘libcamera’` | patch not applied |
| `'Span' is deprecated ... all warnings being treated as errors` | missing `-Wno-error=deprecated-declarations` |
| `ros2: command not found` | ROS not sourced in this shell (`source ~/.bashrc` or a new terminal) |
