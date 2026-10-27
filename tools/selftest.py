#!/usr/bin/env python3
"""
Walk every subsystem and report what answers.

Run this first after installing, and any time something stops working.
It is deliberately read-mostly: nothing moves unless you pass --motion.

    python3 tools/selftest.py
    python3 tools/selftest.py --motion       # also twitch the servos, steering and wheels
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
import warnings
from pathlib import Path

# gpiozero emits noisy warnings about software PWM fallback and
# DistanceSensorNoEcho that clutter the self-test output. We have our
# own pass/fail reporting.
warnings.filterwarnings("ignore", category=Warning, module=r"gpiozero")

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from rasptank import config  # noqa: E402

GREEN, YELLOW, RED, GREY, RESET = "\033[32m", "\033[33m", "\033[31m", "\033[90m", "\033[0m"
if not sys.stdout.isatty():
    GREEN = YELLOW = RED = GREY = RESET = ""

results: list[tuple[str, bool]] = []


def report(name: str, ok: bool, detail: str = "") -> None:
    mark = f"{GREEN}pass{RESET}" if ok else f"{RED}FAIL{RESET}"
    print(f"  [{mark}] {name}" + (f"  {GREY}{detail}{RESET}" if detail else ""))
    results.append((name, ok))


def warn(name: str, detail: str) -> None:
    print(f"  [{YELLOW}note{RESET}] {name}  {GREY}{detail}{RESET}")


def heading(text: str) -> None:
    print(f"\n{text}\n" + "-" * len(text))


def service_is_running() -> bool:
    try:
        return subprocess.run(
            ["systemctl", "is-active", "--quiet", "rasptank.service"], timeout=5
        ).returncode == 0
    except Exception:
        return False


def check_service() -> bool:
    """The firmware holds every GPIO it uses. Two processes cannot share them."""
    if not service_is_running():
        return False
    print(f"\n{YELLOW}The rasptank service is running right now.{RESET}")
    print("  It holds the GPIO pins, so every gpiozero check below would report")
    print("  'GPIO busy' and tell you nothing about your wiring.\n")
    print("      sudo systemctl stop rasptank")
    print("      rasptank-selftest")
    print("      sudo systemctl start rasptank\n")
    if sys.stdin.isatty():
        reply = input("  Stop it now and continue? [Y/n] ").strip().lower()
        if reply in ("", "y", "yes"):
            subprocess.run(["sudo", "systemctl", "stop", "rasptank.service"])
            time.sleep(1.5)
            print(f"  {GREEN}stopped -- remember to start it again afterwards{RESET}")
            return True
    warn("continuing anyway", "GPIO results below are not meaningful")
    return False


def check_system() -> None:
    heading("System")
    try:
        model = Path("/proc/device-tree/model").read_text(errors="ignore").strip("\x00")
    except OSError:
        model = "unknown"
    print(f"  {GREY}{model}{RESET}")
    try:
        release = dict(
            line.split("=", 1) for line in Path("/etc/os-release").read_text().splitlines() if "=" in line
        )
        print(f"  {GREY}{release.get('PRETTY_NAME', '?').strip(chr(34))}"
              f"  ·  Python {sys.version.split()[0]}{RESET}")
    except OSError:
        pass

    report("/dev/i2c-1 present", Path("/dev/i2c-1").exists(),
           "enable with: sudo raspi-config nonint do_i2c 0")
    spi = Path("/dev/spidev0.0").exists()
    report("/dev/spidev0.0 present", spi, "needed for the WS2812 chain")
    report("camera node present", any(Path("/dev").glob("video*")))

    for group in ("i2c", "spi", "gpio", "video"):
        member = group in os.popen("id -nG").read().split()
        if not member:
            warn(f"user not in '{group}' group", f"sudo usermod -aG {group} $USER, then log out and back in")


def _i2c_line_levels():
    """Read the idle level of GPIO2 (SDA) and GPIO3 (SCL) via pinctrl/raspi-gpio.

    Returns ({"sda": bool_high, "scl": bool_high}, raw_text) or (None, reason).
    """
    import re as _re
    for command in (["pinctrl", "get", "2,3"], ["raspi-gpio", "get", "2,3"]):
        try:
            proc = subprocess.run(command, capture_output=True, text=True, timeout=5)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if proc.returncode != 0 or not proc.stdout.strip():
            continue
        levels = {}
        for line in proc.stdout.splitlines():
            if _re.search(r"\b(GPIO\s*2\b|^\s*2:)", line) or "SDA" in line:
                key = "sda"
            elif _re.search(r"\b(GPIO\s*3\b|^\s*3:)", line) or "SCL" in line:
                key = "scl"
            else:
                continue
            if _re.search(r"\bhi\b", line) or "level=1" in line:
                levels[key] = True
            elif _re.search(r"\blo\b", line) or "level=0" in line:
                levels[key] = False
        if "sda" in levels and "scl" in levels:
            return levels, proc.stdout.strip()
    return None, "pinctrl / raspi-gpio not available"


def check_i2c() -> None:
    heading("I2C bus")
    from rasptank.hal import i2c

    # ---- electrical check first: everything below is meaningless if a ----
    # ---- line is stuck low.                                           ----
    levels, detail = _i2c_line_levels()
    lines_ok = None
    if levels is None:
        print(f"  {GREY}could not read pin levels ({detail}){RESET}")
    else:
        lines_ok = levels["sda"] and levels["scl"]
        state = "SDA " + ("hi" if levels["sda"] else "LO") + "  SCL " + ("hi" if levels["scl"] else "LO")
        report("I2C lines idle high", lines_ok, state)
        if not lines_ok:
            print(f"  {RED}The bus is electrically stuck, not misconfigured.{RESET}")
            print("  A line held low makes EVERY address appear to ACK and every")
            print("  read return zeros. The usual cause on this HAT: its I2C chips")
            print("  are unpowered and clamp SDA through their protection diodes.")
            print("    - put a battery in Power In and set the switch to ON, or")
            print("    - plug USB-C into the HAT's OWN Type-C port (not the Pi's)")
            print("    - never feed both at once")
            print("  If it stays low with the HAT powered: shut down, reseat the HAT.")
            report("I2C device checks", False, "skipped -- fix the stuck line first")
            return

    # Disable PCA9685 all-call/sub-addresses (harmless hygiene) before scanning.
    try:
        i2c.write_byte_data(config.PCA9685_ADDRESS, 0x00, 0x00)
        time.sleep(0.01)
    except OSError:
        pass

    try:
        found = i2c.scan()
    except Exception as exc:
        report("I2C scan", False, str(exc))
        return
    ghost = len(found) > 100
    if ghost:
        report("I2C scan valid", False,
               f"{len(found)} addresses ACked -- that is electrically impossible")
        print("  Every address answering means the bus itself is bad (stuck or")
        print("  marginal SDA). See the power notes above; device checks skipped")
        print("  because a pass here would be meaningless.")
        return
    print("  found: " + (", ".join(f"0x{a:02X}" for a in found) if found else "nothing"))
    report(f"PCA9685 at 0x{config.PCA9685_ADDRESS:02X}", config.PCA9685_ADDRESS in found,
           "HAT V3 uses 0x5F, not 0x40 -- check the config if this fails")
    report(f"ADS7830 at 0x{config.ADS7830_ADDRESS:02X}", config.ADS7830_ADDRESS in found)
    if config.OLED_ADDRESS not in found:
        warn("no OLED at 0x3C", "optional module (write-only, may not show even when fitted)")
    elif config.OLED_ENABLED:
        controller = getattr(config, "OLED_CONTROLLER", "ssd1306")
        print(f"  {GREY}OLED present, configured as {controller}. If the screen shows"
              f" random noise,{RESET}")
        print(f"  {GREY}switch OLED_CONTROLLER between 'ssd1306' and 'sh1106'.{RESET}")
    if config.MPU6050_ADDRESS not in found:
        warn("no MPU6050 at 0x68", "optional module; 'steady camera' needs it")


def check_power() -> None:
    heading("Battery")
    from rasptank.hal.adc import BatteryMonitor
    monitor = BatteryMonitor()
    if not monitor.adc.available:
        report("ADS7830 read", False, "no ADC on the bus")
        return
    readings = [v for v in (monitor.read_once() for _ in range(6)) if v is not None]
    if not readings:
        report("battery read", False)
        return
    voltage = sum(readings) / len(readings)
    if voltage < 0.3:
        report("battery voltage present", False, f"{voltage:.2f} V on Vin")
        warn("no pack voltage on Vin", "this also leaves the HAT's I2C chips underpowered -- see the bus check above")
        print(f"  {GREY}  - is the battery plugged into Power In?{RESET}")
        print(f"  {GREY}  - is the HAT slide switch set to ON?{RESET}")
        print(f"  {GREY}  - the switch only gates Vin; USB alone powers the Pi but reads 0 V here{RESET}")
        print(f"  {GREY}  - motors and servos will not move without Vin{RESET}")
        return
    ok = config.BATTERY_EMPTY_V - 1.0 < voltage < config.BATTERY_FULL_V + 1.0
    report("battery voltage plausible", ok, f"{voltage:.2f} V")
    if not ok:
        warn("reading is outside the expected 2S range",
             "if a multimeter disagrees, trim ADC_VREF in config.py")
    elif voltage < config.BATTERY_WARN_V:
        warn("pack is low", "charge before testing the motors")
    left, right = monitor.light_sensors()
    if left is not None:
        print(f"  {GREY}light sensors A1 {left:.2f}  A2 {right:.2f}{RESET}")


def check_gpio() -> None:
    heading("GPIO devices")
    from rasptank.hal import gpio_devices

    switches = gpio_devices.switches()
    for port, pin in config.SWITCH_PINS.items():
        if port in switches.blocked:
            warn(f"LED port {port} (GPIO{pin}) unavailable", switches.blocked[port])
        else:
            report(f"LED port {port} (GPIO{pin})", port in switches.devices)

    ultrasonic = gpio_devices.ultrasonic()
    distance = ultrasonic.stable_distance_cm()
    report("ultrasonic", distance is not None,
           f"{distance} cm" if distance is not None else ultrasonic.error)

    buzzer = gpio_devices.buzzer()
    report("buzzer", buzzer.device is not None, buzzer.error)


def check_leds() -> None:
    heading("WS2812")
    from rasptank.hal import leds
    strip = leds.LedStrip()
    report("SPI open", strip.available, strip.error)
    if strip.available:
        for colour in ((80, 0, 0), (0, 80, 0), (0, 0, 80)):
            strip.set_all(*colour)
            time.sleep(0.25)
        strip.set_all(0, 0, 0)
        print(f"  {GREY}three colour flashes sent -- did the LEDs follow?{RESET}")


def check_imu() -> None:
    heading("IMU")
    from rasptank.hal.imu import MPU6050
    sensor = MPU6050()
    if not sensor.available:
        warn("MPU6050 absent", sensor.error)
        return
    try:
        accel, gyro, temperature = sensor.read_raw()
    except OSError as exc:
        report("MPU6050 read", False, f"{exc} -- check the module is seated")
        return
    magnitude = sum(v * v for v in accel) ** 0.5
    report("accelerometer near 1 g at rest", 0.7 < magnitude < 1.3, f"{magnitude:.2f} g")
    print(f"  {GREY}temp {temperature:.1f} C  gyro {tuple(round(g, 1) for g in gyro)}{RESET}")


def check_camera() -> None:
    heading("Camera")
    try:
        from picamera2 import Picamera2
    except ImportError as exc:
        report("picamera2 import", False, str(exc))
        return
    try:
        cameras = Picamera2.global_camera_info()
    except Exception as exc:
        report("libcamera enumeration", False, str(exc))
        return
    report("camera detected", bool(cameras),
           cameras[0].get("Model", "") if cameras else "check the ribbon cable seating")
    try:
        import cv2  # noqa: F401
        report("OpenCV import", True)
    except ImportError as exc:
        report("OpenCV import", False, str(exc))


def check_ir() -> None:
    heading("Infrared receiver")
    from rasptank.hal.ir import IrReceiver
    receiver = IrReceiver()
    report("GPIO12 claimed", receiver.available, receiver.error)
    if receiver.available:
        print(f"  {GREY}point a remote at the HAT and press a key (4 s window)...{RESET}")
        deadline = time.time() + 4
        while time.time() < deadline and receiver.last_code is None:
            time.sleep(0.1)
        if receiver.last_code is None:
            warn("no IR frame received", "fine if you have no remote; otherwise check the batteries")
        else:
            print(f"  {GREEN}received 0x{receiver.last_code:02X} -> {receiver.last_action}{RESET}")
        receiver.shutdown()


def check_motion() -> None:
    heading("Motion (things will move)")
    from rasptank.hal import motors, servos

    controller = servos.controller()
    print("  centring servos")
    controller.snap_home()
    time.sleep(0.6)
    for channel, name in config.SERVO_NAMES.items():
        print(f"  nudging {name} (channel {channel})")
        controller.move_to(channel, config.SERVO_HOME[channel] + 15)
        time.sleep(0.5)
        controller.move_to(channel, config.SERVO_HOME[channel])
        time.sleep(0.5)
    report("servo sweep completed", True)

    print("  steering left, right, centre")
    from rasptank.hal import steering
    for fraction in (0.5, -0.5, 0.0):
        motors.steer(0, steering.angle_for_fraction(fraction))
        time.sleep(0.6)
    print("  both rear wheels forward, then backward")
    motors.steer(45, 0.0)
    time.sleep(1.0)
    motors.steer(-45, 0.0)
    time.sleep(1.0)
    motors.stop()
    report("motor pulses sent", True,
           "if a wheel ran backwards, flip MOTOR_LEFT_INVERT / MOTOR_RIGHT_INVERT in config.py")


def main() -> int:
    parser = argparse.ArgumentParser(description="RaspTank hardware self-test")
    parser.add_argument("--motion", action="store_true", help="also move servos, steering and wheels")
    parser.add_argument("--skip-ir", action="store_true")
    args = parser.parse_args()

    print("RaspTank self-test")
    stopped_service = check_service()
    check_system()
    check_i2c()
    check_power()
    check_gpio()
    check_leds()
    check_imu()
    check_camera()
    if not args.skip_ir:
        check_ir()
    if args.motion:
        check_motion()

    if stopped_service:
        heading("Restarting the service")
        subprocess.run(["sudo", "systemctl", "start", "rasptank.service"])
        ok_msg = "rasptank.service started again"
        print(f"  {GREEN}{ok_msg}{RESET}")

    failed = [name for name, ok in results if not ok]
    heading("Summary")
    if failed:
        print(f"  {RED}{len(failed)} check(s) failed:{RESET} " + ", ".join(failed))
        print("  Notes above marked 'note' are optional hardware and safe to ignore.")
        return 1
    print(f"  {GREEN}all checks passed{RESET}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
