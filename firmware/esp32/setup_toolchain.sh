#!/usr/bin/env bash
#
# Install what the Pi needs to build and flash the ESP32 sensor board:
# arduino-cli in ~/.local/bin, the esp32 board core and the libraries the
# sketches use, at the versions this robot was built and tested with.
# Safe to run more than once. Run as your normal user, NOT with sudo.
# (scripts/setup_pi.sh runs it; run it on its own on any Linux box too.)
#
# Then: firmware/esp32/esp.sh flash walle    (ESP32 on USB)
#
set -euo pipefail
GREEN=$'\033[32m'; BOLD=$'\033[1m'; OFF=$'\033[0m'
ok() { printf '    %s%s%s\n' "$GREEN" "$1" "$OFF"; }

[ "$(id -u)" -eq 0 ] && { echo "run as your normal user, not with sudo"; exit 1; }

CLI_VERSION=1.1.1
CORE="esp32:esp32@3.3.12"
CORE_URL=https://espressif.github.io/arduino-esp32/package_esp32_index.json
LIBS=("VL53L1X@1.3.1" "Adafruit ADS1X15@2.6.2" "Adafruit BusIO@1.17.4" "U8g2@2.36.19")
BIN="$HOME/.local/bin"
CLI="$BIN/arduino-cli"

if [ -x "$CLI" ] && "$CLI" version | grep -q "Version: $CLI_VERSION"; then
    echo "    arduino-cli $CLI_VERSION already installed"
else
    mkdir -p "$BIN"
    curl -fsSL https://raw.githubusercontent.com/arduino/arduino-cli/master/install.sh \
        | BINDIR="$BIN" sh -s "$CLI_VERSION"
    ok "arduino-cli $CLI_VERSION in $BIN"
fi

[ -f "$HOME/.arduino15/arduino-cli.yaml" ] || "$CLI" config init >/dev/null
"$CLI" config set board_manager.additional_urls "$CORE_URL"
"$CLI" core update-index >/dev/null
if "$CLI" core list | grep -q "^esp32:esp32 *${CORE##*@}"; then
    echo "    $CORE already installed"
else
    "$CLI" core install "$CORE"   # ~1 GB download: the compiler and the ESP-IDF libraries
    ok "$CORE installed"
fi
"$CLI" lib update-index >/dev/null
for lib in "${LIBS[@]}"; do
    "$CLI" lib install "$lib" >/dev/null && ok "library $lib"
done

# esptool talks to the board's USB-serial chip: the user needs dialout.
if ! id -nG | tr ' ' '\n' | grep -qx dialout; then
    sudo usermod -aG dialout "$(id -un)"
    ok "added $(id -un) to dialout (log out and in, or reboot)"
fi
ok "ESP32 toolchain ready: firmware/esp32/esp.sh flash walle"
