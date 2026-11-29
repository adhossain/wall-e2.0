#!/usr/bin/env python3
"""
Live status of everything on the ESP32 from the i2cwatch sketch: I2C
devices, wheel encoders, ADS1115 inputs, INA219, radar, HuskyLens power.
For wiggling wires and spinning wheels.

    firmware/esp32/esp.sh watch          (or: python3 i2cwatch.py /dev/ttyACM0)

Each device shows LIVE or DEAD, how many times it dropped out, and how long
ago the last drop was. A drop also rings the terminal bell. It reconnects by
itself if the ESP32's USB goes away, and keeps the robot awake (robot sleep
switches the USB ports off). Press h to switch the HuskyLens power on/off,
a to pause/resume the ADS1115 and INA219 reads (to rule them out on bus 1).
Ctrl-C to quit.
"""
import atexit
import glob
import os
import signal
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
    ("Head ToF", "bus1", "0x29"), ("OLED", "bus1", "0x3C"), ("INA219 charger", "bus2", "0x40"),
    ("ADS1115", "bus1", "0x48"), ("PCA9548A mux", "bus2", "0x70"),
    ("HuskyLens (mux ch0)", "bus2", "0x32"),
    ("Front ToF", "bus2", "0x30"), ("Rear ToF", "bus2", "0x31"), ("LTC2944", "bus2", "0x64"),
    ("INA219 battery", "bus1", "0x40"),
]
GREEN, RED, YELLOW, DIM, BOLD, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[1m", "\033[0m"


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


EXTRA = {"enc": None, "ana": None, "link": None}
PI_UART = "/dev/ttyS0"
LINK = {"pings": 0, "lost": 0, "last_n": None, "last_t": None, "err": "", "paused": []}


def holders(path):
    """PIDs (not ours) that have path open -- the robot's esp32 node, usually."""
    target, found = os.path.realpath(path), []
    for fd in glob.glob("/proc/[0-9]*/fd/*"):
        try:
            if os.path.realpath(fd) == target:
                pid = int(fd.split("/")[2])
                if pid != os.getpid() and pid not in found:
                    found.append(pid)
        except (OSError, ValueError):
            pass
    return found


def resume_paused():
    for pid in LINK["paused"]:
        try:
            os.kill(pid, signal.SIGCONT)
        except OSError:
            pass
    LINK["paused"] = []


def link_loop():
    """Answers the sketch's PING,<n> on the Pi's UART with PONG,<n>. The robot's
    esp32 node holds the port, so it is paused (SIGSTOP) while watching and
    resumed on exit -- otherwise it would read half the pings."""
    for pid in holders(PI_UART):
        try:
            os.kill(pid, signal.SIGSTOP)
            LINK["paused"].append(pid)
        except OSError:
            pass
    atexit.register(resume_paused)
    while True:
        try:
            with serial.Serial(PI_UART, 115200, timeout=0.5) as ser:
                LINK["err"] = ""
                ser.reset_input_buffer()
                while True:
                    line = ser.readline().decode(errors="replace").strip()
                    if not line.startswith("PING,"):
                        continue
                    try:
                        n = int(line[5:])
                    except ValueError:
                        continue
                    last = LINK["last_n"]
                    if last is not None and n < last:          # the ESP32 restarted
                        LINK["pings"], LINK["lost"] = 0, 0
                    elif last is not None and n > last + 1:
                        LINK["lost"] += n - last - 1
                    LINK["last_n"], LINK["last_t"] = n, time.monotonic()
                    LINK["pings"] += 1
                    ser.write(f"PONG,{n}\n".encode())
        except (serial.SerialException, OSError) as exc:
            LINK["err"] = str(exc)
            time.sleep(1)
RATIO_A0, RATIO_A3 = 30.6, 7.8     # DC jack and USB-C dividers, as built


def fmt(v, unit, digits=2):
    try:
        f = float(v)
    except ValueError:
        return f"{DIM}--{RESET}"
    if f != f:                                  # nan
        return f"{DIM}--{RESET}"
    return f"{f:.{digits}f} {unit}"


def render_link(out):
    out.append(f"\n  {BOLD}Pi link (UART, 115200){RESET}\n")
    now = time.monotonic()
    age = now - LINK["last_t"] if LINK["last_t"] else None
    if age is not None and age < 1.0:
        tx = f"{GREEN}OK{RESET}    {LINK['pings']} pings received, {LINK['lost']} lost"
    elif LINK["err"]:
        tx = f"{RED}FAIL{RESET}  can't open {PI_UART}: {LINK['err'][:60]}"
    else:
        why = f"none for {age:.0f} s" if age is not None else "none yet"
        tx = f"{RED}FAIL{RESET}  {why}: check ESP32 GPIO14 -> Pi pin 10, and GND"
    out.append(f"    ESP32 -> Pi   (GPIO14 -> pin 10)  {tx}\n")
    link = EXTRA["link"]
    if not link:
        rx = f"{DIM}waiting for the ESP32...{RESET}"
    else:
        sent, back, rxbytes, pong_age = (int(x) for x in link)
        if 0 <= pong_age < 1000:
            rx = f"{GREEN}OK{RESET}    {back} answers back of {sent} pings"
        elif age is None or age >= 1.0:
            rx = f"{DIM}can't test until ESP32 -> Pi works{RESET}"
        else:
            rx = (f"{RED}FAIL{RESET}  no answers reach the ESP32 ({rxbytes} bytes in): "
                  f"check Pi pin 8 -> ESP32 GPIO23")
    out.append(f"    Pi -> ESP32   (pin 8 -> GPIO23)   {rx}\n")
    if LINK["paused"]:
        out.append(f"    {DIM}robot's esp32 node paused while watching (resumed on exit){RESET}\n")


def power_line(name, volts, amps, idle_a, pos_text, neg_text, idle_text):
    """'<name>  20.10 V  +1.234 A  24.8 W  battery -> robot' -- watts are |V x A|."""
    try:
        v, a = float(volts), float(amps)
    except ValueError:
        v = a = float("nan")
    if v != v or a != a:
        return f"    {name:<16} {DIM}-- (not answering){RESET}\n"
    watts = abs(v * a)
    where = pos_text if a > idle_a else neg_text if a < -idle_a else f"{DIM}{idle_text}{RESET}"
    return f"    {name:<16} {v:6.2f} V  {a:+7.3f} A  {watts:6.2f} W   {where}\n"


def render_extra(out):
    render_link(out)
    enc, ana = EXTRA["enc"], EXTRA["ana"]
    out.append(f"\n  {BOLD}Encoders{RESET}  {DIM}(forward = count up on both){RESET}\n")
    if enc:
        cl, cr, abl, abr, bl, br = enc
        out.append(f"    LEFT  {int(cl):>8}   A/B {abl}   glitches {bl}\n")
        out.append(f"    RIGHT {int(cr):>8}   A/B {abr}   glitches {br}\n")
    else:
        out.append(f"    {DIM}waiting...{RESET}\n")
    out.append(f"\n  {BOLD}Analog, power, radar{RESET}\n")
    if ana:
        a0, a1, a2, a3, inav, inaa, fps, targets, near = ana[:9]
        batv, bata = (ana[9], ana[10]) if len(ana) >= 11 else ("nan", "nan")
        def times(v, k):
            try:
                f = float(v)
                return f"{DIM}--{RESET}" if f != f else f"{f * k:.1f} V"
            except ValueError:
                return f"{DIM}--{RESET}"
        out.append(f"    ADS A0 DC jack   {fmt(a0, 'V', 3):>16}  -> charger {times(a0, RATIO_A0)}\n")
        out.append(f"    ADS A1 rear cliff {fmt(a1, 'V', 3):>15}\n")
        out.append(f"    ADS A2 front cliff {fmt(a2, 'V', 3):>14}\n")
        out.append(f"    ADS A3 USB-C     {fmt(a3, 'V', 3):>16}  -> adapter {times(a3, RATIO_A3)}\n")
        def volts(v, k):
            try:
                f = float(v) * k
                return f if f == f else 0.0
            except ValueError:
                return 0.0
        jack, usb = volts(a0, RATIO_A0), volts(a3, RATIO_A3)
        plugged = [n for n, v in (("DC jack", jack), ("USB-C", usb)) if v > 15]
        out.append(f"    Chargers plugged in: {GREEN + ', '.join(plugged) + RESET if plugged else DIM + 'none' + RESET}"
                   f"   {DIM}(DC jack {jack:.1f} V, USB-C {usb:.1f} V){RESET}\n")
        out.append(power_line("INA219 battery", batv, bata, 0.02,
                              f"{YELLOW}battery -> robot{RESET} (discharging; net = robot use - charging)",
                              f"{GREEN}charger -> battery{RESET} (charging)",
                              "idle (no current)"))
        out.append(power_line("INA219 charger", inav, inaa, 0.01,
                              f"{GREEN}USB-C charger -> battery/robot{RESET}",
                              f"{RED}battery -> USB-C charger (back-feed! check the ideal diode){RESET}",
                              "not charging"))
        try:
            f = float(fps)
        except ValueError:
            f = 0.0
        radar = (f"{GREEN}{f:.0f} frames/s{RESET}, {targets} target(s)"
                 + (f", nearest {int(near) / 1000:.2f} m" if int(targets) else "")) if f > 0 else f"{RED}no frames{RESET}"
        out.append(f"    Radar LD2450     {radar}\n")
    else:
        out.append(f"    {DIM}waiting...{RESET}\n")


def render(state, last_drop, connected, port):
    out = ["\033[H\033[J", f"{BOLD}WALL-E hardware live watch{RESET}  {DIM}{port or 'no port'}  "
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
        out.append(f"  bus2 lines: SDA(16) {lvl(sda2)}  SCL(27) {lvl(scl2)}\n")
        if husky is not None:
            power = f"{GREEN}ON{RESET}" if husky else f"{RED}OFF{RESET}"
            out.append(f"  HuskyLens power (GPIO18): {power}   {BOLD}press h to switch{RESET}"
                       f"   {DIM}(a: analog reads off/on){RESET}\n")
        render_extra(out)
        out.append(f"\n  {DIM}Wiggle one wire at a time. Drops count every blink, even ones too short to see.{RESET}\n")
    sys.stdout.write("".join(out))
    sys.stdout.flush()


def main():
    given = sys.argv[1] if len(sys.argv) > 1 else None
    threading.Thread(target=keep_awake, daemon=True).start()
    threading.Thread(target=link_loop, daemon=True).start()
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: (resume_paused(), sys.exit(0)))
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
                if p[0] == "E" and len(p) == 7:
                    EXTRA["enc"] = p[1:]
                elif p[0] == "A" and len(p) in (10, 12):
                    EXTRA["ana"] = p[1:]
                elif p[0] == "U" and len(p) == 5:
                    EXTRA["link"] = p[1:]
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
                    elif key == "a":
                        s.write(b"a")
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
