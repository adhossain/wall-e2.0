#!/usr/bin/env bash
#
# Build and flash the ESP32 DevKit V1 from the Pi over USB.
#
#   esp.sh ports              list USB serial ports and what holds them
#   esp.sh build  [sketch]    compile (default sketch: test)
#   esp.sh flash  [sketch]    compile and write to the ESP32
#   esp.sh monitor            show the ESP32's serial output (Ctrl-C to quit)
#   esp.sh watch            live view of all ESP32 hardware: Pi UART link, I2C, encoders, ADS, INA219, radar; h = HuskyLens power (needs the i2cwatch sketch)
#   esp.sh enc                live encoder counts on one line (needs the diag sketch)
#   esp.sh power              live INA219 / ACS712 / pack voltage on one line (walle firmware)
#   esp.sh reset              restart the ESP32 into its firmware (not the bootloader)
#
# Sketches live next to this script: firmware/esp32/<name>/<name>.ino
# Port: set ESP_PORT=/dev/ttyUSB1 to choose one. Otherwise the script uses the
# only USB serial port that no other program has open. The RPLIDAR is also a
# USB serial device (CP2102N chip): it is skipped by name, and any port another
# program holds open is skipped too.
#
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CLI="${ARDUINO_CLI:-$(command -v arduino-cli || echo "$HOME/.local/bin/arduino-cli")}"
FQBN="${ESP_FQBN:-esp32:esp32:esp32doit-devkit-v1}"
BAUD="${ESP_BAUD:-115200}"
BUILD="$HOME/.cache/walle-esp32"

die() { echo "esp.sh: $*" >&2; exit 1; }
[ -x "$CLI" ] || die "arduino-cli not found (expected $HOME/.local/bin/arduino-cli)"

candidates() {
    local seen=() p real
    for p in /dev/serial/by-id/* /dev/ttyUSB* /dev/ttyACM*; do
        [ -e "$p" ] || continue
        real="$(readlink -f "$p")"
        [[ " ${seen[*]-} " == *" $real "* ]] && continue
        seen+=("$real"); echo "$real"
    done
}

holder() {  # which program has the port open, if any
    local pids
    pids="$(fuser "$1" 2>/dev/null | tr -s ' ')" || true
    [ -n "${pids// /}" ] || return 1
    ps -o comm= -p ${pids// /,} 2>/dev/null | sort -u | paste -sd, -
}

name_of() {  # the by-id name, which says which chip it is
    local l
    for l in /dev/serial/by-id/*; do
        [ "$(readlink -f "$l" 2>/dev/null)" = "$1" ] && { basename "$l"; return; }
    done
    echo "?"
}

pick_port() {
    if [ -n "${ESP_PORT:-}" ]; then
        [ -e "$ESP_PORT" ] || die "ESP_PORT=$ESP_PORT does not exist"
        local h; h="$(holder "$ESP_PORT")" && die "$ESP_PORT is open by $h (the lidar?): not flashing it"
        echo "$ESP_PORT"; return
    fi
    local free=() p
    while read -r p; do
        [ -n "$p" ] || continue
        [[ "$(name_of "$p")" == *CP2102N* ]] && continue   # the RPLIDAR C1's USB chip
        holder "$p" >/dev/null || free+=("$p")
    done < <(candidates)
    [ "${#free[@]}" -gt 0 ] || die "no free USB serial port: is the ESP32 plugged in? (esp.sh ports)"
    [ "${#free[@]}" -eq 1 ] || die "several free ports (${free[*]}): pick one with ESP_PORT=... (esp.sh ports)"
    echo "${free[0]}"
}

sketch_dir() {
    local s="${1:-test}"
    [ -d "$s" ] || s="$HERE/$s"
    [ -f "$s/$(basename "$s").ino" ] || die "no sketch at $s/$(basename "$s").ino"
    echo "$s"
}

build() {
    local s; s="$(sketch_dir "${1:-}")"
    "$CLI" compile --fqbn "$FQBN" --build-path "$BUILD/$(basename "$s")" --warnings default "$s"
}

case "${1:-}" in
    ports)
        found=0
        while read -r p; do
            [ -n "$p" ] || continue; found=1
            h="$(holder "$p")" || h="free"
            printf '%-14s %-8s %s\n' "$p" "$h" "$(name_of "$p")"
        done < <(candidates)
        [ "$found" -eq 1 ] || echo "no USB serial ports"
        ;;
    build)
        build "${2:-}"
        ;;
    flash)
        port="$(pick_port)"
        build "${2:-}"
        s="$(sketch_dir "${2:-}")"
        echo "flashing $(basename "$s") to $port ($(name_of "$port"))"
        # esptool locks the port itself (flock), which keeps the lidar driver off it
        "$CLI" upload --fqbn "$FQBN" --input-dir "$BUILD/$(basename "$s")" -p "$port" "$s" \
            || die "flashing failed (or the port is locked by another program)"
        ;;
    monitor)
        port="$(pick_port)"
        exec flock -n "$port" "$CLI" monitor -p "$port" --config "baudrate=$BAUD"
        ;;
    watch)
        port="$(pick_port)"
        exec python3 "$HERE/i2cwatch.py" "$port"
        ;;
    enc)
        port="$(pick_port)"
        exec python3 - "$port" <<'PY'
import serial, sys
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 115200; s.timeout = 1; s.exclusive = True
s.dtr = False; s.rts = False; s.open()
print("Live encoder counts (Ctrl-C to quit). Forward should count UP on both.")
try:
    while True:
        p = s.readline().decode(errors="replace").split()
        if len(p) == 7 and p[0] == "ENC":
            sys.stdout.write(f"\r  LEFT {int(p[1]):>7} (A/B {p[5]})   RIGHT {int(p[2]):>7} (A/B {p[6]})   glitches L {p[3]} R {p[4]}   ")
            sys.stdout.flush()
except KeyboardInterrupt:
    print()
PY
        ;;
    power)
        port="$(pick_port)"
        exec python3 - "$port" <<'PY'
import serial, sys
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 115200; s.timeout = 1; s.exclusive = True
s.dtr = False; s.rts = False; s.open()
print("Live power readings (Ctrl-C to quit). Needs the walle firmware.")
print("INA219 = charger line (+ = into the battery), ACS712 = robot load, pack = voltage sensor on A0")
ina = acs = pack = None
try:
    while True:
        p = s.readline().decode(errors="replace").strip().split("*")[0].split(",")
        if p[0] == "$P" and len(p) == 3:
            ina = (int(p[1]) / 100.0, int(p[2]) / 1000.0)      # mA (0.1 ohm), V at VIN-
        elif p[0] == "$A" and len(p) == 4:
            a0, a1 = int(p[1]), int(p[2])
            pack = a0 * 5 / 1000.0 if a0 >= 0 else None
            acs = (a1 / 1000.0 - 1.25) / 0.033 if a1 >= 0 else None   # nominal zero, 33 mV/A at the pin
        else:
            continue
        line = "  INA219 " + (f"{ina[0]:+8.1f} mA  VIN- {ina[1]:5.2f} V" if ina else "   (none)          ")
        line += "   ACS712 load " + (f"{acs:5.2f} A" if acs is not None else "  -  ")
        line += "   pack " + (f"{pack:4.2f} V" if pack is not None else " - ")
        sys.stdout.write("\r" + line + "   "); sys.stdout.flush()
except KeyboardInterrupt:
    print()
PY
        ;;
    reset)
        port="$(pick_port)"
        # EN low via RTS with GPIO0 (DTR) released, then let go: a normal boot.
        python3 - "$port" <<'PY'
import serial, sys, time
s = serial.Serial(); s.port = sys.argv[1]; s.baudrate = 115200; s.dtr = False; s.rts = False; s.open()
s.rts = True; time.sleep(0.1); s.rts = False; time.sleep(0.05); s.close()
print("ESP32 restarted")
PY
        ;;
    *)
        sed -n '3,17p' "$0" | sed 's/^# \{0,1\}//'
        exit 1
        ;;
esac
