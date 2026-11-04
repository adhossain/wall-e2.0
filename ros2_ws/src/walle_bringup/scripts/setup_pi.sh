#!/usr/bin/env bash
#
# One-time setup of a Raspberry Pi 4 on Ubuntu 24.04 + ROS 2 Jazzy for Wall-E.
# Safe to run more than once. Run as your normal user, NOT with sudo.
#
#   1. apt packages (Python hardware libs, rplidar_ros, laser_filters)
#   2. boot config lines (I2C, SPI, and the overlay that frees BCM7)
#   3. hardware groups for your user
#   4. netplan profile for the Pi Zero USB link
#   5. colcon build, HTTPS certificate, systemd service
#
set -euo pipefail
GREEN=$'\033[32m'; YELLOW=$'\033[33m'; BOLD=$'\033[1m'; OFF=$'\033[0m'
step() { printf '\n%s==> %s%s\n' "$BOLD" "$1" "$OFF"; }
ok()   { printf '    %s%s%s\n' "$GREEN" "$1" "$OFF"; }
warn() { printf '    %s%s%s\n' "$YELLOW" "$1" "$OFF"; }

[ "$(id -u)" -eq 0 ] && { echo "run as your normal user, not with sudo"; exit 1; }
BRINGUP="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WS="$(cd "$BRINGUP/../.." && pwd)"
USER_NAME="$(id -un)"
BOOT_CONFIG=/boot/firmware/config.txt
REBOOT=0

step "Installing packages"
# NOT ros-jazzy-camera-ros: it pulls in ros-jazzy-libcamera (upstream), which
# shadows the Raspberry Pi libcamera fork in /usr/local and breaks the
# source-built camera_ros behind wall-e-camera.service (same soname, other ABI).
sudo apt-get update
sudo apt-get install -y --no-install-recommends \
    python3-smbus2 python3-lgpio python3-spidev python3-serial python3-pil \
    python3-numpy python3-opencv python3-flask python3-psutil python3-websockets \
    python3-yaml i2c-tools openssl espeak-ng python3-cffi python3-srt python3-tqdm \
    ros-jazzy-rplidar-ros ros-jazzy-laser-filters \
    ros-jazzy-cv-bridge ros-jazzy-rosbag2-storage-mcap python3-colcon-common-extensions
ok "packages installed"

step "Boot configuration ($BOOT_CONFIG)"
ensure() {
    if grep -qE "^[[:space:]]*$2" "$BOOT_CONFIG"; then
        echo "    already set: $1"
    else
        echo "$1" | sudo tee -a "$BOOT_CONFIG" >/dev/null
        ok "added: $1"; REBOOT=1
    fi
}
grep -q '^\[all\]' "$BOOT_CONFIG" || echo '[all]' | sudo tee -a "$BOOT_CONFIG" >/dev/null
ensure "dtparam=i2c_arm=on" "dtparam=i2c_arm=on"
ensure "dtparam=i2c_arm_baudrate=50000" "dtparam=i2c_arm_baudrate"
ensure "dtparam=spi=on" "dtparam=spi=on"
# One chip select and no MISO: frees BCM7 (CE1) for the left encoder's
# channel B, and BCM9. Without it the encoder claim fails with "GPIO busy".
ensure "dtoverlay=spi0-1cs,no_miso" "dtoverlay=spi0-1cs"
# Heatsink fan on GPIO26 through an NPN low-side switch: the kernel turns it
# on at 60 C and off about 10 C lower. The console shows its state.
ensure "dtoverlay=gpio-fan,gpiopin=26,temp=60000" "dtoverlay=gpio-fan"

step "Hardware groups for $USER_NAME"
# On Ubuntu's Pi image /dev/gpiochip*, /dev/i2c-* and /dev/spidev* belong to
# dialout; Raspberry Pi OS uses gpio/i2c/spi. Join whichever exist.
for group in dialout video gpio i2c spi; do
    if getent group "$group" >/dev/null && ! id -nG "$USER_NAME" | tr ' ' '\n' | grep -qx "$group"; then
        sudo usermod -aG "$group" "$USER_NAME"; ok "added to $group"; REBOOT=1
    fi
done

step "CPU governor access (sleep mode)"
sudo install -m 644 "$BRINGUP/tmpfiles/walle-cpufreq.conf" /etc/tmpfiles.d/walle-cpufreq.conf
sudo systemd-tmpfiles --create /etc/tmpfiles.d/walle-cpufreq.conf && ok "governor writable by dialout"
# The console's Restart service / Restart Pi / Shut down buttons: sudo for
# exactly those three commands, checked by visudo before it goes live.
if sudo visudo -cf "$BRINGUP/sudoers/walle-power" >/dev/null; then
  sudo install -m 440 "$BRINGUP/sudoers/walle-power" /etc/sudoers.d/walle-power && ok "power buttons allowed"
fi

step "Pi Zero USB link (usb0, 192.168.7.1/24, no gateway)"
if [ ! -f /etc/netplan/60-usb-link.yaml ]; then
    sudo install -m 600 "$BRINGUP/netplan/60-usb-link.yaml" /etc/netplan/60-usb-link.yaml
    sudo netplan generate && ok "netplan profile installed (applies on reboot)"
else
    echo "    already installed"
fi

step "Retiring the old firmware's service, if present"
if systemctl list-unit-files 2>/dev/null | grep -q '^rasptank.service'; then
    sudo systemctl disable --now rasptank.service || true
    warn "rasptank.service disabled (it would fight over the hardware and port 5000)"
fi

step "Building the workspace"
# ROS's setup scripts read unset variables, which `set -u` turns into a
# fatal error -- so relax it just for the source.
set +u
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash
set -u
(cd "$WS" && colcon build --symlink-install)
ok "built $WS"

step "HTTPS certificate"
[ -f "$HOME/.walle/certs/cert.pem" ] || bash "$BRINGUP/scripts/make_cert.sh"

step "systemd service"
sed -e "s|@USER@|$USER_NAME|g" -e "s|@WS@|$WS|g" "$BRINGUP/systemd/walle.service" \
    | sudo tee /etc/systemd/system/walle.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable walle.service >/dev/null
ok "walle.service enabled"

step "Done"
if [ "$REBOOT" -eq 1 ]; then
    warn "Reboot required (boot config or group membership changed):  sudo reboot"
fi
cat <<INFO

    sudo systemctl start walle         start the robot
    journalctl -u walle -f             watch it
    https://$(hostname -I | awk '{print $1}'):5000     control panel

  Then re-measure everything positional -- see README.md, "Calibration".
INFO
