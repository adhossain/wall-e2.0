#!/usr/bin/env bash
#
# One-time setup of ROS 2 Jazzy and the Pi camera (OV5647) on a Raspberry Pi 4
# running Ubuntu 24.04. Safe to run more than once. Run as your normal user,
# NOT with sudo. See ../docs/ros2-camera-setup.md for what each step is for.
#
#   1. apt sources (noble-updates, ROS 2)
#   2. ROS 2 Jazzy
#   3. Raspberry Pi libcamera fork, built from source into /usr/local
#   4. video group for your user
#   5. camera workspace (~/ros2_ws): camera_ros (patched) + wall_e_bringup
#   6. wall-e-camera.service
#
#   FORCE_LIBCAMERA=1 ./setup_camera.sh    rebuild libcamera even if installed
#   CAMERA_WS=/path ./setup_camera.sh      workspace other than ~/ros2_ws
#
set -euo pipefail
GREEN=$'\033[32m'; YELLOW=$'\033[33m'; RED=$'\033[31m'; BOLD=$'\033[1m'; OFF=$'\033[0m'
step() { printf '\n%s==> %s%s\n' "$BOLD" "$1" "$OFF"; }
ok()   { printf '    %s%s%s\n' "$GREEN" "$1" "$OFF"; }
warn() { printf '    %s%s%s\n' "$YELLOW" "$1" "$OFF"; }
die()  { printf '%s%s%s\n' "$RED" "$1" "$OFF"; exit 1; }

[ "$(id -u)" -eq 0 ] && die "run as your normal user, not with sudo"
. /etc/os-release
[ "$VERSION_ID" = "24.04" ] || die "expected Ubuntu 24.04 (ROS 2 Jazzy), found $PRETTY_NAME"

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
USER_NAME="$(id -un)"
WS="${CAMERA_WS:-$HOME/ros2_ws}"
SRC="$HOME/src"
REBOOT=0

# The versions this robot runs. Newer ones may need the patch redone.
LIBCAMERA_REPO=https://github.com/raspberrypi/libcamera.git
LIBCAMERA_TAG=v0.7.2+rpt20261009
LIBCAMERA_VERSION=0.7.2
CAMERA_ROS_REPO=https://github.com/christianrauch/camera_ros.git
CAMERA_ROS_COMMIT=73bc59749f453cd2ddc5dc25f49a1dedf4415f13

step "apt sources"
# The Pi image shipped without noble-updates: installed libraries were newer
# than their -dev packages and ROS failed with "held broken packages".
SOURCES=/etc/apt/sources.list.d/ubuntu.sources
if grep -qE '^Suites:.*noble-updates' "$SOURCES"; then
    echo "    noble-updates already enabled"
else
    sudo cp "$SOURCES" "$SOURCES.bak"
    sudo sed -i 's/^Suites: noble$/Suites: noble noble-updates/' "$SOURCES"
    ok "noble-updates enabled (backup: $SOURCES.bak)"
fi
if [ -f /etc/apt/sources.list.d/ros2.sources ]; then
    echo "    ROS 2 apt source already installed"
else
    sudo apt-get update
    sudo apt-get install -y software-properties-common curl
    sudo add-apt-repository -y universe
    ver=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
          | grep -F tag_name | awk -F\" '{print $4}')
    curl -sL -o /tmp/ros2-apt-source.deb \
        "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ver}/ros2-apt-source_${ver}.${VERSION_CODENAME}_all.deb"
    sudo dpkg -i /tmp/ros2-apt-source.deb
    ok "ROS 2 apt source $ver installed"
fi

step "ROS 2 Jazzy"
sudo apt-get update
sudo apt-get install -y ros-jazzy-ros-base ros-dev-tools \
    ros-jazzy-image-transport-plugins ros-jazzy-camera-info-manager ros-jazzy-cv-bridge \
    v4l-utils
ok "ros-jazzy-ros-base installed"
# Its libcamera.so.0.7 has the same soname as the Pi fork but another ABI;
# camera_ros then crashes on start-up.
if dpkg -s ros-jazzy-libcamera >/dev/null 2>&1; then
    die "ros-jazzy-libcamera is installed; remove it (sudo apt remove ros-jazzy-libcamera ros-jazzy-camera-ros) and run again"
fi

step "libcamera (Raspberry Pi fork, $LIBCAMERA_TAG)"
if [ "$(pkg-config --modversion libcamera 2>/dev/null || true)" = "$LIBCAMERA_VERSION" ] && [ -z "${FORCE_LIBCAMERA:-}" ]; then
    echo "    libcamera $LIBCAMERA_VERSION already installed (FORCE_LIBCAMERA=1 to rebuild)"
else
    sudo apt-get install -y meson ninja-build pkg-config cmake \
        python3-yaml python3-ply python3-jinja2 libyaml-dev libgnutls28-dev openssl libssl-dev \
        libdw-dev libunwind-dev libudev-dev libevent-dev libdrm-dev libjpeg-dev libtiff-dev \
        libpython3-dev pybind11-dev python3-pybind11
    mkdir -p "$SRC"
    [ -d "$SRC/libcamera" ] || git clone "$LIBCAMERA_REPO" "$SRC/libcamera"
    git -C "$SRC/libcamera" fetch --tags -q
    git -C "$SRC/libcamera" checkout -q "$LIBCAMERA_TAG"
    rm -rf "$SRC/libcamera/build"
    # Pi 4 = vc4 pipeline. No gstreamer, qcam or v4l2 shim: nothing here needs them.
    (cd "$SRC/libcamera" && meson setup build --buildtype=release -Dprefix=/usr/local \
        -Dpipelines=rpi/vc4 -Dipas=rpi/vc4 -Dv4l2=false -Dgstreamer=disabled -Dtest=false \
        -Dlc-compliance=disabled -Dcam=enabled -Dqcam=disabled -Ddocumentation=disabled \
        -Dpycamera=disabled)
    # -j3: four jobs can run a 4 GB Pi out of memory.
    ninja -C "$SRC/libcamera/build" -j3
    sudo ninja -C "$SRC/libcamera/build" install
    sudo ldconfig
    ok "libcamera $(pkg-config --modversion libcamera) installed in /usr/local"
fi

step "video group for $USER_NAME"
if id -nG "$USER_NAME" | tr ' ' '\n' | grep -qx video; then
    echo "    already in video"
else
    sudo usermod -aG video "$USER_NAME"; ok "added to video"; REBOOT=1
fi

step "Camera workspace ($WS)"
mkdir -p "$WS/src"
[ -d "$WS/src/camera_ros" ] || git clone "$CAMERA_ROS_REPO" "$WS/src/camera_ros"
if [ "$(git -C "$WS/src/camera_ros" rev-parse HEAD)" != "$CAMERA_ROS_COMMIT" ]; then
    git -C "$WS/src/camera_ros" fetch -q
    git -C "$WS/src/camera_ros" checkout -q "$CAMERA_ROS_COMMIT"
fi
# libcamera 0.7 dropped libcamera::dynamic_extent for std::dynamic_extent.
PATCH="$HERE/camera_ros-libcamera-0.7.patch"
if git -C "$WS/src/camera_ros" apply --check -R "$PATCH" 2>/dev/null; then
    echo "    libcamera 0.7 patch already applied"
else
    git -C "$WS/src/camera_ros" apply "$PATCH"; ok "libcamera 0.7 patch applied"
fi
rm -rf "$WS/src/wall_e_bringup"
cp -r "$HERE/wall_e_bringup" "$WS/src/"
ok "wall_e_bringup copied"

# ROS's setup scripts read unset variables, which `set -u` turns into a
# fatal error -- so relax it just for the source.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update -q
rosdep install -y --from-paths "$WS/src" --ignore-src --rosdistro jazzy --skip-keys=libcamera
# camera_ros builds with -Werror; libcamera 0.7 deprecates Span, still used there.
(cd "$WS" && PKG_CONFIG_PATH="/usr/local/lib/aarch64-linux-gnu/pkgconfig:${PKG_CONFIG_PATH:-}" \
    MAKEFLAGS=-j2 colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_CXX_FLAGS="-Wno-error=deprecated-declarations")
ok "built $WS"

step "systemd service"
sed -e "s|@USER@|$USER_NAME|g" -e "s|@HOME@|$HOME|g" -e "s|@WS@|$WS|g" \
    "$HERE/systemd/wall-e-camera.service" \
    | sudo tee /etc/systemd/system/wall-e-camera.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable wall-e-camera.service >/dev/null
ok "wall-e-camera.service enabled"

step "Done"
if [ "$REBOOT" -eq 1 ]; then
    warn "Reboot required (group membership changed):  sudo reboot"
fi
cat <<INFO

    sudo systemctl restart wall-e-camera     start the camera
    journalctl -u wall-e-camera -f           watch it
    ros2 topic hz /camera/image_raw          expect ~30 Hz

INFO
