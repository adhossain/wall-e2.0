#!/usr/bin/env python3
"""
Live I2C device status from the i2cwatch sketch, for wiggling wires.

    firmware/esp32/esp.sh watch          (or: python3 i2cwatch.py /dev/ttyACM0)

Each device shows LIVE or DEAD, how many times it dropped out, and how long
ago the last drop was. A drop also rings the terminal bell. It reconnects by
itself if the ESP32's USB goes away, and keeps the robot awake (robot sleep
switches the USB ports off). Press h to switch the HuskyLens power on/off.
Ctrl-C to quit.
"""
import glob
import select
import ssl
import sys
import termios
import threading
import time
import tty
import urllib.request

import serial

DEVICES = [  # same order as the sketch
    ("Head ToF", "bus1", "0x29"), ("OLED", "bus1", "0x3C"), ("INA219", "bus1", "0x40"),
    ("ADS1115", "bus1", "0x48"), ("PCA9548A mux", "bus1", "0x70"),
    ("HuskyLens (mux ch0)", "bus1", "0x32"),
    ("Front ToF", "bus2", "0x30"), ("Rear ToF", "bus2", "0x31"), ("LTC2944", "bus2", "0x64"),
]
GREEN, RED, DIM, BOLD, RESET = "\033[32m", "\033[31m", "\033[2m", "\033[1m", "\033[0m"


def keep_awake() -> None:
    context = ssl._create_unverified_context()
    while True:
        try:
            urllib.request.urlopen("https://localhost:5000/api/command?c=wake", timeout=5,
                                   context=context).read()
        except Exception:
            pass
        time.sleep(30)


def find_port(given):
    if given:
        return given
    ports = sorted(glob.glob("/dev/ttyACM*")) + sorted(glob.glob("/dev/ttyUSB*"))
    ports = [p for p in ports if "CP2102N" not in open_name(p)]   # skip the lidar
    return ports[0] if ports else None


def open_name(port):
    for link in glob.glob("/dev/serial/by-id/*"):
        try:
            import os
            if os.path.realpath(link) == os.path.realpath(port):
                return link
        except OSError:
            pass
    return ""


def render(state, last_drop, connected, port):
    out = ["\033[H\033[J", f"{BOLD}WALL-E I2C live watch{RESET}  {DIM}{port or 'no port'}  "
           f"{'connected' if connected else 'waiting for the ESP32...'}  Ctrl-C quits{RESET}\n\n"]
    if state:
        bits, drops, lines, husky = state
        for i, (name, bus, addr) in enumerate(DEVICES):
            on = bits >> i & 1
            status = f"{GREEN}LIVE{RESET}" if on else f"{RED}DEAD{RESET}"
            if i == 5 and husky == 0:
                status = f"{DIM}OFF {RESET}"
            ago = ""
            if last_drop.get(i):
                ago = f"  last drop {time.monotonic() - last_drop[i]:5.1f} s ago"
            out.append(f"  {name:<21} {bus} {addr}   {status}   drops {drops[i]:>4}{ago}\n")
        sda1, scl1, sda2, scl2 = lines
        def lvl(v):
            return f"{GREEN}high{RESET}" if v else f"{RED}LOW (held down!){RESET}"
        out.append(f"\n  bus1 lines: SDA(21) {lvl(sda1)}  SCL(22) {lvl(scl1)}\n")
        out.append(f"  bus2 lines: SDA(16) {lvl(sda2)}  SCL(17) {lvl(scl2)}\n")
        if husky is not None:
            power = f"{GREEN}ON{RESET}" if husky else f"{RED}OFF{RESET}"
            out.append(f"  HuskyLens power (GPIO18): {power}   {BOLD}press h to switch{RESET}\n")
        out.append(f"\n  {DIM}Wiggle one wire at a time. Drops count every blink, even ones too short to see.{RESET}\n")
    sys.stdout.write("".join(out))
    sys.stdout.flush()


def main():
    given = sys.argv[1] if len(sys.argv) > 1 else None
    threading.Thread(target=keep_awake, daemon=True).start()
    state, last_drop, prev_drops = None, {}, None
    while True:
        port = find_port(given)
        if not port:
            render(state, last_drop, False, None)
            time.sleep(1)
            continue
        try:
            s = serial.Serial()
            s.port, s.baudrate, s.timeout = port, 115200, 0.5
            s.dtr = s.rts = False
            s.open()
            last_draw = 0.0
            while True:
                line = s.readline().decode(errors="replace").strip()
                p = line.split(",")
                if p[0] == "W" and len(p) in (3 + len(DEVICES) + 4, 3 + len(DEVICES) + 5):
                    bits = int(p[2])
                    drops = [int(x) for x in p[3:3 + len(DEVICES)]]
                    lines = [int(x) for x in p[3 + len(DEVICES):7 + len(DEVICES)]]
                    husky = int(p[-1]) if len(p) == 3 + len(DEVICES) + 5 else None
                    if prev_drops is not None and len(prev_drops) == len(drops):
                        for i, (a, b) in enumerate(zip(prev_drops, drops)):
                            if b > a:
                                last_drop[i] = time.monotonic()
                                sys.stdout.write("\a")
                    prev_drops = drops
                    state = (bits, drops, lines, husky)
                if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                    key = sys.stdin.read(1).lower()
                    if key == "h" and state and state[3] is not None:
                        s.write(b"0" if state[3] else b"1")
                if time.monotonic() - last_draw > 0.1:
                    render(state, last_drop, True, port)
                    last_draw = time.monotonic()
        except (serial.SerialException, OSError):
            render(state, last_drop, False, port)
            prev_drops = None                     # the ESP32 restarted: counts begin again
            time.sleep(1)


if __name__ == "__main__":
    saved = termios.tcgetattr(sys.stdin) if sys.stdin.isatty() else None
    try:
        if saved:
            tty.setcbreak(sys.stdin)          # single key presses, no Enter needed
        main()
    except KeyboardInterrupt:
        pass
    finally:
        if saved:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, saved)
        sys.stdout.write(RESET + "\n")
