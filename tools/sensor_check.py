#!/usr/bin/env python3
"""
RaspTank2 hardware check — standalone, no firmware dependencies.

Tests raw hardware directly so failures are unambiguous. In particular the
ultrasonic tests use raw edge timing rather than gpiozero, because gpiozero
reports max_distance when a sensor is dead, which is indistinguishable from
"wide open space" and has already caused one crash on this robot.

Run:  python3 sensor_check.py
Needs: lgpio, smbus2   (sudo apt install python3-lgpio python3-smbus2)
"""

import subprocess
import sys
import time

try:
    import lgpio
except ImportError:
    sys.exit("lgpio missing:  sudo apt install python3-lgpio")

try:
    from smbus2 import SMBus
except ImportError:
    sys.exit("smbus2 missing:  sudo apt install python3-smbus2")


# ---------------------------------------------------------------- pin map
PIN = {
    "sonar_front_trig": 23,
    "sonar_front_echo": 24,
    "sonar_rear_trig": 5,
    "sonar_rear_echo": 6,
    "enc_left_a": 13,
    "enc_left_b": 19,
    "enc_right_a": 4,
    "enc_right_b": 7,
    "line_left": 17,
    "line_mid": 27,
    "line_right": 22,
    "ir": 12,
    "buzzer": 18,
}

I2C_BUS = 1
ADDR_ADS1115 = 0x48
ADDR_PCA9685 = 0x5F
ADDR_OLED = 0x3C
ADDR_MPU6050 = 0x68

EXPECTED_I2C = {
    ADDR_PCA9685: "PCA9685 servo/PWM driver",
    ADDR_ADS1115: "ADS1115 ADC (battery + cliff)",
    ADDR_OLED: "OLED display",
    ADDR_MPU6050: "MPU6050 IMU",
}

ADS_MUX = {0: 0xC3, 1: 0xD3, 2: 0xE3, 3: 0xF3}  # single-ended A0..A3, PGA +/-4.096V
ADS_LSB_V = 4.096 / 32768.0

BATTERY_DIVIDER = 5.0  # R_TOP 4k / R_BOTTOM 1k  ->  5:1

ZERO_IP = "192.168.7.2"

_chip = None


def chip():
    """Open the GPIO chip once and reuse it."""
    global _chip
    if _chip is None:
        for n in (0, 4):
            try:
                _chip = lgpio.gpiochip_open(n)
                return _chip
            except Exception:
                continue
        sys.exit("Could not open a gpiochip (tried 0 and 4)")
    return _chip


def free(pin):
    try:
        lgpio.gpio_free(chip(), pin)
    except Exception:
        pass


def ok(msg):
    print(f"  \033[32mPASS\033[0m  {msg}")


def bad(msg):
    print(f"  \033[31mFAIL\033[0m  {msg}")


def warn(msg):
    print(f"  \033[33mWARN\033[0m  {msg}")


def head(msg):
    print(f"\n=== {msg} ===")


def pause(msg="Press Enter to continue..."):
    try:
        input(msg)
    except (EOFError, KeyboardInterrupt):
        raise SystemExit


# ---------------------------------------------------------------- i2c
def test_i2c():
    head("I2C bus scan")
    found = {}
    with SMBus(I2C_BUS) as bus:
        for addr in range(0x03, 0x78):
            try:
                bus.read_byte(addr)  # never write_quick: BCM2835 can't do zero-length
                found[addr] = True
            except OSError:
                pass

    for addr, name in EXPECTED_I2C.items():
        if addr in found:
            ok(f"0x{addr:02X}  {name}")
        else:
            bad(f"0x{addr:02X}  {name} — NOT RESPONDING")

    extra = set(found) - set(EXPECTED_I2C)
    if extra:
        warn("Unexpected addresses: " + ", ".join(f"0x{a:02X}" for a in sorted(extra)))
        warn("If these look like PCA9685 ghosts, all-call is enabled again.")


# ---------------------------------------------------------------- ads1115
def ads_read(channel):
    """Single-shot read of one ADS1115 channel. Returns volts."""
    with SMBus(I2C_BUS) as bus:
        cfg = ADS_MUX[channel]
        bus.write_i2c_block_data(ADDR_ADS1115, 0x01, [cfg, 0x83])
        time.sleep(0.01)
        raw = bus.read_i2c_block_data(ADDR_ADS1115, 0x00, 2)
    value = (raw[0] << 8) | raw[1]
    if value > 0x7FFF:
        value -= 0x10000
    return value * ADS_LSB_V


def test_ads():
    head("ADS1115 analogue channels")
    try:
        volts = [ads_read(c) for c in range(4)]
    except OSError as e:
        bad(f"ADS1115 not readable: {e}")
        return

    batt = volts[0] * BATTERY_DIVIDER
    print(f"  A0 battery : {volts[0]:.3f} V at pin  ->  {batt:.2f} V pack")
    if 6.0 < batt < 13.0:
        ok("Battery voltage plausible")
    else:
        bad("Battery reading outside 6-13 V — check divider or wiring")

    print(f"  A1 cliff   : {volts[1]:.3f} V")
    if volts[1] < 0.05:
        bad("Cliff sensor reading ~0 V — check 5V, GND and signal wire")
    elif volts[1] > 3.2:
        warn("Cliff reading very high — sensor may be seeing something very close")
    else:
        ok("Cliff sensor producing a signal")

    print(f"  A2 spare   : {volts[2]:.3f} V   (floating, expected)")
    print(f"  A3 spare   : {volts[3]:.3f} V   (floating, expected)")


def test_cliff_calibrate():
    head("Cliff sensor calibration")
    print("The Sharp GP2Y0A21 outputs HIGHER voltage when something is CLOSER.")
    print("Floor visible = high reading. Edge/drop = low reading.\n")

    pause("Place the tank flat on the floor, then press Enter...")
    on_floor = [ads_read(1) for _ in range(10)]
    time.sleep(0.02)
    floor_v = sum(on_floor) / len(on_floor)
    print(f"  On floor : {floor_v:.3f} V   (spread {min(on_floor):.3f}-{max(on_floor):.3f})")

    pause("\nNow hang the front over a table edge, then press Enter...")
    over_edge = [ads_read(1) for _ in range(10)]
    edge_v = sum(over_edge) / len(over_edge)
    print(f"  Over edge: {edge_v:.3f} V   (spread {min(over_edge):.3f}-{max(over_edge):.3f})")

    gap = floor_v - edge_v
    print()
    if gap < 0.3:
        bad(f"Only {gap:.3f} V difference — too little to threshold reliably.")
        print("       Check the mounting angle. At 13 cm height the beam must")
        print("       travel >10 cm, so angle it ~45 degrees forward and down.")
        print("       Also make sure no part of the chassis is in the beam.")
    else:
        threshold = (floor_v + edge_v) / 2
        ok(f"Clear {gap:.3f} V separation")
        print(f"\n  Suggested config:  CLIFF_THRESHOLD_V = {threshold:.3f}")
        print(f"  Reading below {threshold:.3f} V  ->  cliff detected, stop")


# ---------------------------------------------------------------- sonar
def ping(trig, echo, timeout=0.06):
    """
    Raw HC-SR04 read. Returns (distance_cm, status).
    status: 'ok' | 'no_echo' | 'stuck_high'
    Deliberately NOT gpiozero — a dead sensor must not look like open space.
    """
    lgpio.gpio_write(chip(), trig, 0)
    time.sleep(0.002)
    lgpio.gpio_write(chip(), trig, 1)
    time.sleep(0.00001)
    lgpio.gpio_write(chip(), trig, 0)

    t0 = time.perf_counter()
    while lgpio.gpio_read(chip(), echo) == 0:
        if time.perf_counter() - t0 > timeout:
            return None, "no_echo"

    start = time.perf_counter()
    while lgpio.gpio_read(chip(), echo) == 1:
        if time.perf_counter() - start > 0.04:
            return None, "stuck_high"
    end = time.perf_counter()

    return (end - start) * 17150.0, "ok"


def _sonar_once(name, trig, echo):
    lgpio.gpio_claim_output(chip(), trig, 0)
    lgpio.gpio_claim_input(chip(), echo)
    time.sleep(0.05)

    results = []
    statuses = []
    for _ in range(10):
        d, st = ping(trig, echo)
        statuses.append(st)
        if st == "ok":
            results.append(d)
        time.sleep(0.07)

    free(trig)
    free(echo)

    good = len(results)
    print(f"  {name}: {good}/10 valid readings")

    if good == 0:
        bad(f"{name} — no echo at all. Check 5V, GND, trig and echo wiring.")
        if "stuck_high" in statuses:
            print("       Echo line stuck high — suspect a wiring short.")
        return None

    results.sort()
    median = results[len(results) // 2]
    spread = results[-1] - results[0]
    print(f"  {name}: median {median:.1f} cm, spread {spread:.1f} cm")

    if good < 7:
        warn(f"{name} — intermittent ({good}/10). Check connections.")
    elif spread > 20:
        warn(f"{name} — noisy. Is it aimed at a flat surface?")
    else:
        ok(f"{name} reading consistently")
    return median


def test_sonar_front():
    head("Front ultrasonic (BCM23 trig / BCM24 echo)")
    print("Point the front at a flat wall roughly 30-50 cm away.\n")
    pause()
    _sonar_once("Front", PIN["sonar_front_trig"], PIN["sonar_front_echo"])


def test_sonar_rear():
    head("Rear ultrasonic (BCM5 trig / BCM6 echo)")
    print("Point the rear at a flat wall roughly 30-50 cm away.")
    print("Echo must come through the 1k/2k divider — 5 V direct will")
    print("damage the Pi input over time.\n")
    pause()
    _sonar_once("Rear", PIN["sonar_rear_trig"], PIN["sonar_rear_echo"])


def test_sonar_crosstalk():
    head("Ultrasonic crosstalk check")
    print("Two HC-SR04s at 40 kHz can hear each other's bursts. This fires")
    print("them alternately with a gap and checks the readings stay stable.\n")
    pause("Place the tank where both sensors see a wall, then press Enter...")

    ft, fe = PIN["sonar_front_trig"], PIN["sonar_front_echo"]
    rt, re = PIN["sonar_rear_trig"], PIN["sonar_rear_echo"]

    for p in (ft, rt):
        lgpio.gpio_claim_output(chip(), p, 0)
    for p in (fe, re):
        lgpio.gpio_claim_input(chip(), p)
    time.sleep(0.05)

    front, rear = [], []
    for _ in range(15):
        d, st = ping(ft, fe)
        if st == "ok":
            front.append(d)
        time.sleep(0.03)  # settle before firing the other
        d, st = ping(rt, re)
        if st == "ok":
            rear.append(d)
        time.sleep(0.03)

    for p in (ft, fe, rt, re):
        free(p)

    for label, vals in (("Front", front), ("Rear", rear)):
        if not vals:
            bad(f"{label} gave nothing during interleaved test")
            continue
        vals.sort()
        spread = vals[-1] - vals[0]
        median = vals[len(vals) // 2]
        print(f"  {label}: median {median:.1f} cm, spread {spread:.1f} cm, n={len(vals)}")
        if spread > 30:
            warn(f"{label} unstable when interleaved — increase the gap between pings")
        else:
            ok(f"{label} stable at 30 ms interleave")


# ---------------------------------------------------------------- encoders
def test_encoders():
    head("Wheel encoders")
    print("LA=BCM13  LB=BCM19 (X4)  RA=BCM4  RB=BCM7")
    print("Counts edges on all four channels for 8 seconds.")
    print("Turn BOTH tracks by hand, a few full turns each.\n")
    pause()

    counts = {"LA": 0, "LB": 0, "RA": 0, "RB": 0}
    pins = {
        "LA": PIN["enc_left_a"],
        "LB": PIN["enc_left_b"],
        "RA": PIN["enc_right_a"],
        "RB": PIN["enc_right_b"],
    }

    cbs = []
    for name, pin in pins.items():
        lgpio.gpio_claim_alert(chip(), pin, lgpio.BOTH_EDGES)

        def make(n):
            def handler(c, g, level, tick):
                counts[n] += 1
            return handler

        cbs.append(lgpio.callback(chip(), pin, lgpio.BOTH_EDGES, make(name)))

    print("  Counting... turn the tracks now.")
    time.sleep(8)

    for cb in cbs:
        cb.cancel()
    for pin in pins.values():
        free(pin)

    print()
    for name in ("LA", "LB", "RA", "RB"):
        print(f"  {name}: {counts[name]} edges")

    left = counts["LA"] + counts["LB"]
    right = counts["RA"] + counts["RB"]

    print()
    if left == 0:
        bad("Left encoder silent — check blue (VCC) and black (GND)")
    elif abs(counts["LA"] - counts["LB"]) > max(counts["LA"], counts["LB"]) * 0.2:
        warn("Left A and B differ by >20% — one channel may be flaky")
    else:
        ok(f"Left encoder healthy ({left} edges)")

    if right == 0:
        bad("Right encoder silent — check blue (VCC) and black (GND)")
    elif abs(counts["RA"] - counts["RB"]) > max(counts["RA"], counts["RB"]) * 0.2:
        warn("Right A and B differ by >20% — one channel may be flaky")
    else:
        ok(f"Right encoder healthy ({right} edges)")


def test_encoder_idle():
    head("Encoder idle noise")
    print("LA=BCM13  LB=BCM19 (X4)  RA=BCM4  RB=BCM7")
    print("Counting for 5 seconds with the tracks STILL.")
    print("Anything above a handful of edges means electrical noise.\n")
    pause("Make sure nothing is touching the tracks, then press Enter...")

    counts = {"LA": 0, "LB": 0, "RA": 0, "RB": 0}
    pins = {
        "LA": PIN["enc_left_a"], "LB": PIN["enc_left_b"],
        "RA": PIN["enc_right_a"], "RB": PIN["enc_right_b"],
    }
    cbs = []
    for name, pin in pins.items():
        lgpio.gpio_claim_alert(chip(), pin, lgpio.BOTH_EDGES)

        def make(n):
            def handler(c, g, level, tick):
                counts[n] += 1
            return handler

        cbs.append(lgpio.callback(chip(), pin, lgpio.BOTH_EDGES, make(name)))

    time.sleep(5)
    for cb in cbs:
        cb.cancel()
    for pin in pins.values():
        free(pin)

    total = sum(counts.values())
    print(f"  Idle edges: {counts}")
    if total <= 4:
        ok("Clean idle, no electrical noise")
    else:
        bad(f"{total} spurious edges at rest — check grounding and cable routing")


# ---------------------------------------------------------------- line sensors
def test_line():
    head("Line tracking sensors (BCM17 / BCM27 / BCM22)")
    pins = {
        "Left  (17)": PIN["line_left"],
        "Mid   (27)": PIN["line_mid"],
        "Right (22)": PIN["line_right"],
    }
    for pin in pins.values():
        lgpio.gpio_claim_input(chip(), pin)

    print("Live readings for 10 seconds. Wave your hand under each sensor —")
    print("the value should change.\n")

    seen = {name: set() for name in pins}
    end = time.time() + 10
    while time.time() < end:
        row = []
        for name, pin in pins.items():
            v = lgpio.gpio_read(chip(), pin)
            seen[name].add(v)
            row.append(f"{name}={v}")
        print("   " + "  ".join(row), end="\r", flush=True)
        time.sleep(0.15)

    print("\n")
    for pin in pins.values():
        free(pin)

    for name in pins:
        if len(seen[name]) > 1:
            ok(f"{name} changed state")
        else:
            warn(f"{name} stayed at {seen[name].pop()} — did you cover it?")


# ---------------------------------------------------------------- ir
def test_ir():
    head("IR receiver (BCM12)")
    print("Press any button on the remote within 10 seconds.\n")

    pin = PIN["ir"]
    lgpio.gpio_claim_alert(chip(), pin, lgpio.BOTH_EDGES)
    edges = []

    def handler(c, g, level, tick):
        edges.append(tick)

    cb = lgpio.callback(chip(), pin, lgpio.BOTH_EDGES, handler)
    time.sleep(10)
    cb.cancel()
    free(pin)

    n = len(edges)
    print(f"  {n} edges captured")
    if n == 0:
        bad("Nothing received — check the receiver and remote batteries")
    elif n < 20:
        warn(f"Only {n} edges — possibly noise rather than a real frame")
    else:
        ok(f"Receiver working ({n} edges — Sony SIRC frames are ~26 edges)")


# ---------------------------------------------------------------- buzzer
def test_buzzer():
    head("Buzzer (BCM18)")
    pin = PIN["buzzer"]

    # The pin MUST be claimed as an output before tx_pwm, otherwise tx_pwm
    # returns a negative error code and nothing is driven at all. The first
    # version of this script omitted that and reported a working buzzer as
    # failed.
    rc = lgpio.gpio_claim_output(chip(), pin, 0)
    if rc != 0:
        bad(f"Could not claim BCM18 (rc={rc}) — is the rasptank service running?")
        print("       sudo systemctl stop rasptank")
        return

    print("Sweeping frequency — a passive buzzer is sharply resonant, so it")
    print("is much louder near its natural frequency (usually 2-4 kHz).\n")

    loudest = []
    for freq in (1000, 2000, 2500, 3000, 4000):
        r = lgpio.tx_pwm(chip(), pin, freq, 50)
        print(f"  {freq:5d} Hz  {'ok' if r >= 0 else f'ERROR {r}'}")
        loudest.append(freq)
        time.sleep(0.5)
        lgpio.tx_pwm(chip(), pin, 0, 0)
        time.sleep(0.15)

    free(pin)

    ans = input("\n  Did you hear tones? [y/N] ").strip().lower()
    if ans == "y":
        ok("Buzzer working")
        which = input("  Which frequency was loudest? (blank to skip) ").strip()
        if which:
            print(f"  Use {which} Hz in firmware for maximum volume.")
    else:
        bad("Buzzer silent — try gpiozero TonalBuzzer(18), Adeept's own method")


# ---------------------------------------------------------------- lidar / usb
def test_lidar():
    head("RPLIDAR C1 USB enumeration")
    try:
        out = subprocess.run(
            ["bash", "-c", "ls -l /dev/ttyUSB* 2>/dev/null"],
            capture_output=True, text=True,
        ).stdout.strip()
    except Exception as e:
        bad(f"Could not list devices: {e}")
        return

    if not out:
        bad("No /dev/ttyUSB* found — is the adapter plugged in?")
        print("       Check:  lsusb    (expect a CP210x or similar)")
        return

    print(out)
    ok("Serial adapter present")
    print("\n  Note: enumeration only. Scan data needs the Slamtec driver.")
    print("  Is the motor spinning? If not, check the USB adapter's 5V.")


# ---------------------------------------------------------------- zero link
def test_zero():
    head("Pi Zero link and audio")
    r = subprocess.run(
        ["ping", "-c", "2", "-W", "2", ZERO_IP], capture_output=True, text=True
    )
    if r.returncode == 0:
        ok(f"Zero reachable at {ZERO_IP}")
    else:
        bad(f"No reply from {ZERO_IP}")
        print("       Check: the usb-link connection is up on both ends,")
        print("       and the Zero is powered from HAT 5V (not via USB).")
        return

    print("\n  Audio must be tested on the Zero itself. SSH in and run:")
    print(f"    ssh adnan@{ZERO_IP}")
    print("    speaker-test -c 2 -t wav -l 1 -D hw:0,0")
    print("    arecord -D hw:0,0 -f S16_LE -r 48000 -c 2 -d 5 t.wav")
    print("    sox t.wav -n stat 2>&1 | grep -i maximum")
    print("\n  Expect ~0.16 maximum amplitude. If 'Headphone' is muted again,")
    print("    amixer -c 0 sset 'Headphone' 80% unmute")


# ---------------------------------------------------------------- menu
TESTS = [
    ("I2C bus scan", test_i2c),
    ("ADS1115 channels (battery + cliff)", test_ads),
    ("Cliff sensor calibration", test_cliff_calibrate),
    ("Front ultrasonic", test_sonar_front),
    ("Rear ultrasonic", test_sonar_rear),
    ("Ultrasonic crosstalk", test_sonar_crosstalk),
    ("Encoders (turn by hand)", test_encoders),
    ("Encoder idle noise", test_encoder_idle),
    ("Line sensors", test_line),
    ("IR receiver", test_ir),
    ("Buzzer", test_buzzer),
    ("Lidar USB", test_lidar),
    ("Pi Zero link", test_zero),
]


def main():
    print("RaspTank2 hardware check")
    print("Motors, servos, LEDs, OLED and camera are covered by rasptank-selftest.")

    while True:
        print("\n" + "-" * 52)
        for i, (name, _) in enumerate(TESTS, 1):
            print(f"  {i:2d}. {name}")
        print("   a. Run all (skips calibration)")
        print("   q. Quit")

        choice = input("\nSelect: ").strip().lower()
        if choice == "q":
            break
        if choice == "a":
            for name, fn in TESTS:
                if fn is test_cliff_calibrate:
                    continue
                try:
                    fn()
                except SystemExit:
                    break
                except Exception as e:
                    bad(f"{name} raised: {e}")
            continue
        if choice.isdigit() and 1 <= int(choice) <= len(TESTS):
            name, fn = TESTS[int(choice) - 1]
            try:
                fn()
            except SystemExit:
                pass
            except Exception as e:
                bad(f"{name} raised: {e}")
        else:
            print("  Not a valid choice.")


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nInterrupted.")
    finally:
        if _chip is not None:
            for p in PIN.values():
                free(p)
            lgpio.gpiochip_close(_chip)
