#!/usr/bin/env bash
#
# RaspTank firmware installer for Raspberry Pi OS 13 (Trixie).
#
# Safe to run more than once. Run it as your normal user, NOT with sudo --
# it will ask for sudo where it needs it, and it needs to know who you are
# so the service and the calibration file land in the right home directory.
#
set -euo pipefail

BOLD=$'\033[1m'; GREEN=$'\033[32m'; YELLOW=$'\033[33m'; RED=$'\033[31m'; DIM=$'\033[90m'; OFF=$'\033[0m'
step()  { printf '\n%s==> %s%s\n' "$BOLD" "$1" "$OFF"; }
ok()    { printf '    %s%s%s\n' "$GREEN" "$1" "$OFF"; }
note()  { printf '    %s%s%s\n' "$DIM" "$1" "$OFF"; }
warn()  { printf '    %s%s%s\n' "$YELLOW" "$1" "$OFF"; }
die()   { printf '\n%sError: %s%s\n' "$RED" "$1" "$OFF" >&2; exit 1; }

PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SERVICE_NAME="rasptank.service"
VENV_DIR="$PROJECT_DIR/.venv"
BOOT_CONFIG="/boot/firmware/config.txt"
[ -f "$BOOT_CONFIG" ] || BOOT_CONFIG="/boot/config.txt"

REBOOT_NEEDED=0

# ---------------------------------------------------------------------------
step "Checking the system"

[ "$(id -u)" -eq 0 ] && die "run this as your normal user, not with sudo"
RUN_USER="$(id -un)"
RUN_HOME="$HOME"

if [ ! -e /proc/device-tree/model ]; then
    die "this does not look like a Raspberry Pi"
fi
MODEL="$(tr -d '\0' < /proc/device-tree/model)"
note "$MODEL"

DEBIAN_MAJOR="$(cut -d. -f1 /etc/debian_version 2>/dev/null || echo 0)"
if [ "$DEBIAN_MAJOR" -lt 13 ]; then
    warn "this targets Debian 13 (Trixie); you are on Debian $DEBIAN_MAJOR."
    warn "It will probably still work, but the package names are chosen for Trixie."
    read -rp "    Continue anyway? [y/N] " reply
    [[ "$reply" =~ ^[Yy]$ ]] || exit 1
else
    ok "Debian $DEBIAN_MAJOR (Trixie or newer)"
fi
note "Python $(python3 --version 2>&1 | cut -d' ' -f2)"

# ---------------------------------------------------------------------------
step "Installing system packages"
note "this is the part that failed on the original firmware: every dependency"
note "below comes from apt, so there are no source builds and no pinned wheels"

sudo apt-get update

APT_PACKAGES=(
    python3-full python3-venv python3-pip
    python3-flask python3-numpy python3-pil python3-psutil
    python3-gpiozero python3-lgpio python3-spidev
    python3-picamera2 python3-opencv
    i2c-tools
)
sudo apt-get install -y --no-install-recommends "${APT_PACKAGES[@]}"
ok "core packages installed"

# Optional extras: nice to have, but not worth failing the install over.
for optional in python3-smbus2 python3-websockets python3-smbus; do
    if sudo apt-get install -y --no-install-recommends "$optional" >/dev/null 2>&1; then
        note "installed $optional"
    else
        note "$optional not available from apt, will try pip"
    fi
done

# ---------------------------------------------------------------------------
step "Enabling I2C, SPI and the camera"

ensure_config_line() {
    local line="$1" match="$2"
    if grep -qE "^[[:space:]]*${match}" "$BOOT_CONFIG"; then
        note "already set: $line"
    else
        echo "$line" | sudo tee -a "$BOOT_CONFIG" >/dev/null
        ok "added to $(basename "$BOOT_CONFIG"): $line"
        REBOOT_NEEDED=1
    fi
}

if ! grep -q '^\[all\]' "$BOOT_CONFIG"; then
    echo '[all]' | sudo tee -a "$BOOT_CONFIG" >/dev/null
fi
ensure_config_line "dtparam=i2c_arm=on"        "dtparam=i2c_arm=on"
ensure_config_line "dtparam=spi=on"            "dtparam=spi=on"
# One chip select and no MISO: frees GPIO7 and GPIO9 so LED port 1 on the HAT
# stays usable while SPI drives the WS2812 chain on GPIO10.
ensure_config_line "dtoverlay=spi0-1cs,no_miso" "dtoverlay=spi0-1cs"
ensure_config_line "camera_auto_detect=1"      "camera_auto_detect=1"

if ! grep -qE '^[[:space:]]*i2c[-_]dev' /etc/modules 2>/dev/null; then
    echo 'i2c-dev' | sudo tee -a /etc/modules >/dev/null
    ok "i2c-dev added to /etc/modules"
fi

# ---------------------------------------------------------------------------
step "Adding $RUN_USER to the hardware groups"
for group in i2c spi gpio video dialout; do
    if getent group "$group" >/dev/null; then
        if id -nG "$RUN_USER" | tr ' ' '\n' | grep -qx "$group"; then
            note "already in $group"
        else
            sudo usermod -aG "$group" "$RUN_USER"
            ok "added to $group"
            REBOOT_NEEDED=1
        fi
    fi
done

# ---------------------------------------------------------------------------
step "Creating the Python environment"
note "a venv with --system-site-packages: picamera2 and OpenCV stay where apt"
note "put them, and anything missing gets pip-installed alongside"

python3 -m venv --system-site-packages "$VENV_DIR"
"$VENV_DIR/bin/pip" install --quiet --upgrade pip

MISSING=()
"$VENV_DIR/bin/python" -c "import smbus2" 2>/dev/null || \
    "$VENV_DIR/bin/python" -c "import smbus" 2>/dev/null || MISSING+=("smbus2")
"$VENV_DIR/bin/python" -c "import flask" 2>/dev/null || MISSING+=("flask")
"$VENV_DIR/bin/python" -c "import psutil" 2>/dev/null || MISSING+=("psutil")
"$VENV_DIR/bin/python" -c "import websockets" 2>/dev/null || MISSING+=("websockets")

if [ "${#MISSING[@]}" -gt 0 ]; then
    note "pip installing: ${MISSING[*]}"
    "$VENV_DIR/bin/pip" install --quiet "${MISSING[@]}"
fi
ok "environment ready at $VENV_DIR"

# ---------------------------------------------------------------------------
step "Retiring the old Adeept services, if present"
for old in Adeept_Robot.service wifi-hotspot-manager.service; do
    if systemctl list-unit-files 2>/dev/null | grep -q "^$old"; then
        sudo systemctl disable --now "$old" >/dev/null 2>&1 || true
        warn "disabled $old (the file is left in place; delete it if you want)"
    fi
done
if [ -f "$RUN_HOME/startup.sh" ] && grep -q "WebServer.py" "$RUN_HOME/startup.sh" 2>/dev/null; then
    mv "$RUN_HOME/startup.sh" "$RUN_HOME/startup.sh.bak"
    warn "moved the old startup.sh aside"
fi

# ---------------------------------------------------------------------------
step "Installing the service"

sudo tee "/etc/systemd/system/$SERVICE_NAME" >/dev/null <<UNIT
[Unit]
Description=Adeept RaspTank firmware (Robot HAT V3)
After=network-online.target
Wants=network-online.target

[Service]
Type=simple
User=$RUN_USER
Group=$RUN_USER
SupplementaryGroups=i2c spi gpio video
WorkingDirectory=$PROJECT_DIR
Environment=PYTHONUNBUFFERED=1
ExecStart=$VENV_DIR/bin/python -m rasptank
Restart=on-failure
RestartSec=5
KillSignal=SIGTERM
TimeoutStopSec=10

[Install]
WantedBy=multi-user.target
UNIT

sudo systemctl daemon-reload
sudo systemctl enable "$SERVICE_NAME" >/dev/null
ok "$SERVICE_NAME installed and enabled"

sudo tee /usr/local/bin/rasptank-selftest >/dev/null <<WRAPPER
#!/bin/sh
exec "$VENV_DIR/bin/python" "$PROJECT_DIR/tools/selftest.py" "\$@"
WRAPPER
sudo chmod +x /usr/local/bin/rasptank-selftest

sudo tee /usr/local/bin/rasptank >/dev/null <<WRAPPER
#!/bin/sh
# Run the firmware in the foreground for debugging.
cd "$PROJECT_DIR" || exit 1
exec "$VENV_DIR/bin/python" -m rasptank "\$@"
WRAPPER
sudo chmod +x /usr/local/bin/rasptank
ok "commands installed: rasptank, rasptank-selftest"

# ---------------------------------------------------------------------------
step "Done"

IP_ADDRESS="$(hostname -I 2>/dev/null | awk '{print $1}')"
echo
if [ "$REBOOT_NEEDED" -eq 1 ]; then
    warn "Reboot required -- boot config and/or group membership changed."
    echo
    echo "    sudo reboot"
    echo
    echo "  After it comes back:"
else
    echo "  Next steps:"
fi
cat <<INFO

    rasptank-selftest              check every subsystem
    rasptank-selftest --motion     also twitch the servos and tracks
    sudo systemctl start rasptank  start the firmware now
    journalctl -u rasptank -f      watch the log

  Control panel:  http://${IP_ADDRESS:-<pi-address>}:5000

INFO
