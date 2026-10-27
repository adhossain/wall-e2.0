#!/usr/bin/env python3
"""
RaspTank2 — Sharp GP2Y0A21 cliff sensor calibration.

Produces every number needed to set CLIFF_THRESHOLD_V and the confirm-count,
in one pass. Standalone except for an optional motors phase, which imports
the firmware's motor HAL if it can find it.

The Sharp outputs HIGHER voltage when something is CLOSER.
  floor visible = high reading        edge / drop = low reading

IMPORTANT: stop the firmware first.

    sudo systemctl stop rasptank

Not for GPIO reasons — the cliff sensor is on I2C. The firmware's
BatteryMonitor thread drives the same ADS1115 MUX, and if it interleaves
between this script's config write and its read, you get the battery
voltage back labelled as a cliff reading. That looks exactly like a
momentary cliff and would poison the calibration.

Run (venv python, so the optional motors phase can import the firmware):

    ~/rasptank2-trixie/.venv/bin/python cliff_cal.py

Plain `python3 cliff_cal.py` also works; you just lose the motors phase.
"""

from __future__ import annotations

import statistics
import sys
import time
from pathlib import Path

try:
    from smbus2 import SMBus
except ImportError:
    sys.exit("smbus2 missing:  sudo apt install python3-smbus2")


# ---------------------------------------------------------------- constants
I2C_BUS = 1
ADDR_ADS1115 = 0x48
ADS_MUX = {0: 0xC3, 1: 0xD3, 2: 0xE3, 3: 0xF3}   # single-ended A0..A3, PGA +/-4.096 V
ADS_LSB_V = 4.096 / 32768.0
CH_CLIFF = 1

SAMPLES = 40            # ~0.5 s per burst at ~12 ms a conversion
LOG_PATH = Path.home() / "cliff_cal_last.txt"   # written as each burst lands,
                                                # so a dropped SSH session on
                                                # the way to the next room
                                                # does not lose the run
MOTOR_SPEED = 32        # matches config.AVOID_SPEED

GREEN, RED, YELLOW, DIM, RESET = "\033[32m", "\033[31m", "\033[33m", "\033[2m", "\033[0m"


def ok(m):    print(f"  {GREEN}OK{RESET}    {m}")
def bad(m):   print(f"  {RED}FAIL{RESET}  {m}")
def warn(m):  print(f"  {YELLOW}WARN{RESET}  {m}")
def head(m):  print(f"\n{'=' * 64}\n{m}\n{'=' * 64}")


# ---------------------------------------------------------------- sampling
def read_cliff() -> float | None:
    """Single-shot read of A1. Returns volts, or None if the bus refused."""
    try:
        with SMBus(I2C_BUS) as bus:
            bus.write_i2c_block_data(ADDR_ADS1115, 0x01, [ADS_MUX[CH_CLIFF], 0x83])
            time.sleep(0.01)
            raw = bus.read_i2c_block_data(ADDR_ADS1115, 0x00, 2)
    except OSError:
        return None
    value = (raw[0] << 8) | raw[1]
    if value > 0x7FFF:
        value -= 0x10000
    return value * ADS_LSB_V


def burst(n: int = SAMPLES) -> tuple[list[float], int, float]:
    """n samples. Returns (values, failed_reads, seconds_elapsed)."""
    values: list[float] = []
    fails = 0
    started = time.monotonic()
    for _ in range(n):
        v = read_cliff()
        if v is None:
            fails += 1
        else:
            values.append(v)
    return values, fails, time.monotonic() - started


class Result:
    def __init__(self, label: str, values: list[float], fails: int, elapsed: float):
        self.label = label
        self.values = values
        self.fails = fails
        self.elapsed = elapsed
        self.min = min(values) if values else 0.0
        self.max = max(values) if values else 0.0
        self.mean = statistics.fmean(values) if values else 0.0
        self.sd = statistics.pstdev(values) if len(values) > 1 else 0.0

    def report(self) -> None:
        if not self.values:
            bad(f"{self.label}: no readable samples at all")
            return
        print(f"  {self.label}")
        print(f"    mean {self.mean:.3f} V   min {self.min:.3f} V   "
              f"max {self.max:.3f} V   sd {self.sd:.4f} V")
        print(f"    {DIM}{len(self.values)} samples in {self.elapsed:.2f} s "
              f"({self.elapsed / max(1, len(self.values)) * 1000:.1f} ms each), "
              f"{self.fails} failed reads{RESET}")
        if self.fails:
            warn(f"{self.fails} failed ADC reads — is the firmware still running?")
        if self.max > 3.2:
            warn("readings above 3.2 V — confirm the ADS1115 VDD rail can take it")


def log_result(r: "Result") -> None:
    """Append one measurement to LOG_PATH immediately."""
    if not r.values:
        return
    try:
        with open(LOG_PATH, "a", encoding="utf-8") as handle:
            handle.write(f"{r.label:<34} mean {r.mean:.3f}  min {r.min:.3f}  "
                         f"max {r.max:.3f}  sd {r.sd:.4f}  fails {r.fails}\n")
    except OSError as exc:
        warn(f"could not write {LOG_PATH}: {exc}")


def measure(label: str, prompt: str) -> Result:
    input(f"\n{prompt}\n  Press Enter when ready...")
    print(f"  sampling {SAMPLES}x ...")
    values, fails, elapsed = burst()
    r = Result(label, values, fails, elapsed)
    r.report()
    log_result(r)
    return r


# ---------------------------------------------------------------- phases
def phase_disconnected() -> Result | None:
    head("PHASE 1 — dead-sensor signature")
    print("What does A1 read with NO sensor attached? This decides whether a")
    print("failed Sharp is detectable at all. If an unplugged input floats HIGH,")
    print("a dead sensor reads as 'floor present', the reflex never fires, and")
    print("the car drives off the table with no warning — the same failure mode")
    print("as an HC-SR04 pinned at max range.")
    if input("\n  Unplug the Sharp's SIGNAL wire from A1 and test? [y/N] ").strip().lower() != "y":
        warn("skipped — CliffSensor will get a conservative health check by default")
        return None
    return measure("A1 disconnected", "  Signal wire OFF A1. Leave the wire clear of other pins.")


def phase_floors() -> list[Result]:
    head("PHASE 2 — on-floor readings, one per surface")
    print("The Sharp is a reflectance device: dark carpet returns far less light")
    print("than pale tile and reads lower. The LOWEST on-floor reading across")
    print("every surface the car actually drives on is the ceiling for the")
    print("threshold — not the average of any one of them.")
    print(f"\n  {DIM}Reconnect the signal wire to A1 before continuing.{RESET}")

    results: list[Result] = []
    while True:
        label = input("\n  Surface name (e.g. 'living room tile'), or Enter to finish: ").strip()
        if not label:
            break
        results.append(measure(f"floor: {label}",
                               f"  Car sitting flat on {label}, front clear of obstructions."))
    return results


def phase_edges() -> list[Result]:
    head("PHASE 3 — over-edge readings")
    print("At minimum: the front hanging over a table edge. If the car will meet")
    print("steps or door thresholds, add a shallow one too — under 10 cm the")
    print("Sharp's response curve folds back on itself, so a low step can read")
    print("like floor. Better to find that now than on a staircase.")

    results: list[Result] = []
    first = True
    while True:
        prompt = ("  Drop description (e.g. 'table edge', '8 cm step'), "
                  f"{'required' if first else 'or Enter to finish'}: ")
        label = input("\n" + prompt).strip()
        if not label:
            if first:
                print("  Need at least one.")
                continue
            break
        results.append(measure(f"edge: {label}",
                               f"  Front of the car hanging over: {label}."))
        first = False
    return results


def phase_motors() -> Result | None:
    head("PHASE 4 — motor PWM noise (optional but recommended)")
    print("DRV8833 PWM rides the 5 V rail and the Sharp's analog output picks it")
    print("up. A threshold set from a stationary robot can false-trigger the")
    print("instant it starts moving.")

    try:
        sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))
        from rasptank.hal import motors  # type: ignore
    except Exception as exc:
        warn(f"can't import the firmware's motor HAL ({exc})")
        warn("skipping — run with ~/rasptank2-trixie/.venv/bin/python to enable")
        return None

    print(f"\n  {RED}PUT THE CAR ON BLOCKS.{RESET} Both rear wheels must spin free.")
    print(f"  It will drive both rear wheels forward at {MOTOR_SPEED}% for ~1 second,")
    print("  wheels straight. Guards are bypassed: the cliff guard would read this")
    print("  same ADC mid-sample, and the sonars are irrelevant on blocks.")
    if input("  Rear wheels off the ground and clear? [y/N] ").strip().lower() != "y":
        warn("skipped")
        return None

    print("  running motors and sampling ...")
    try:
        motors._output(MOTOR_SPEED, MOTOR_SPEED)   # unguarded, see above
        time.sleep(0.2)                     # let the current settle
        values, fails, elapsed = burst()
    finally:
        try:
            motors._output(0.0, 0.0)              # brake
            time.sleep(0.2)
            motors.coast()
        except Exception:
            pass

    r = Result("floor: motors running", values, fails, elapsed)
    r.report()
    log_result(r)
    return r


# ---------------------------------------------------------------- verdict
def verdict(floors: list[Result], edges: list[Result],
            motors_result: Result | None, dead: Result | None) -> None:
    head("RESULT")

    all_floors = [r for r in floors + ([motors_result] if motors_result else []) if r.values]
    all_edges = [r for r in edges if r.values]
    if not all_floors or not all_edges:
        bad("not enough data to set a threshold")
        return

    worst_floor = min(all_floors, key=lambda r: r.min)
    worst_edge = max(all_edges, key=lambda r: r.max)
    floor_low, edge_high = worst_floor.min, worst_edge.max
    gap = floor_low - edge_high

    print(f"  Worst-case floor LOW   {floor_low:.3f} V   ({worst_floor.label})")
    print(f"  Worst-case edge  HIGH  {edge_high:.3f} V   ({worst_edge.label})")
    print(f"  Usable separation      {gap:.3f} V\n")

    if gap < 0.3:
        bad(f"only {gap:.3f} V of separation — cannot threshold this reliably")
        print("\n  The mounting angle is the usual cause. The deck is ~13 cm high and")
        print("  the Sharp's minimum range is 10 cm, so straight down sits inside the")
        print("  blind zone. Aim it ~45 degrees forward-and-down: an ~18 cm beam path")
        print("  landing ~13 cm ahead. Also check nothing on the chassis clips the beam.")
        if gap > 0:
            print(f"\n  {DIM}For reference only, do not ship this: "
                  f"midpoint would be {(floor_low + edge_high) / 2:.3f} V{RESET}")
        return

    # Bias the threshold toward the floor side: a missed cliff is unrecoverable,
    # a false cliff is merely annoying, and the confirm-count below absorbs noise.
    threshold = edge_high + 0.60 * gap
    ok(f"{gap:.3f} V separation — good")

    worst_sd = max(r.sd for r in all_floors + all_edges)
    confirm = max(3, min(6, int(0.05 / max(0.012, worst_sd / 4)) or 3))
    per_sample_ms = worst_floor.elapsed / max(1, len(worst_floor.values)) * 1000

    print(f"\n  {GREEN}CLIFF_THRESHOLD_V = {threshold:.2f}{RESET}")
    print(f"    reading below {threshold:.2f} V  ->  cliff, stop everything")
    print(f"    margin to floor {floor_low - threshold:.3f} V   "
          f"margin to edge {threshold - edge_high:.3f} V")
    print(f"\n  {GREEN}CLIFF_CONFIRM_SAMPLES = {confirm}{RESET}")
    print(f"    ~{confirm * per_sample_ms:.0f} ms to trip, worst observed sd "
          f"{worst_sd:.4f} V")

    # The firmware discards readings above CLIFF_MAX_PLAUSIBLE_V as the
    # Sharp's spurious over-a-void spikes. On a new mount the real floor can
    # sit above the old ceiling, and then every floor reading is thrown away.
    try:
        sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))
        from rasptank import config as fw_config  # type: ignore
        ceiling = fw_config.CLIFF_MAX_PLAUSIBLE_V
    except Exception:
        ceiling = None
    floor_high = max(r.max for r in all_floors)
    if ceiling is not None:
        suggested_ceiling = round(floor_high + 0.20, 2)
        print()
        if floor_high >= ceiling - 0.05:
            bad(f"floor reads up to {floor_high:.3f} V, at or above the firmware's "
                f"CLIFF_MAX_PLAUSIBLE_V = {ceiling:.2f}")
            print("        Real floor readings would be discarded as spikes.")
        else:
            ok(f"floor max {floor_high:.3f} V is under CLIFF_MAX_PLAUSIBLE_V = {ceiling:.2f}")
        print(f"\n  {GREEN}CLIFF_MAX_PLAUSIBLE_V = {suggested_ceiling:.2f}{RESET}"
              f"   (highest floor + 0.20 V; anything above is a spike)")

    if dead and dead.values:
        print()
        if dead.mean >= threshold:
            bad(f"disconnected A1 floats at {dead.mean:.3f} V, ABOVE the threshold")
            print("        A dead sensor will read as 'floor present' and the reflex")
            print("        will never fire. CliffSensor needs its own health check —")
            print("        I'll build one on a stuck-reading counter, same shape as")
            print("        ULTRASONIC_PINNED_LIMIT.")
        else:
            ok(f"disconnected A1 sits at {dead.mean:.3f} V, below the threshold")
            print("        A dead sensor fails safe: it reads as a permanent cliff and")
            print("        the car refuses to move, which is loud and obvious.")

    print(f"\n{'-' * 64}\nPaste this back:\n{'-' * 64}")
    for r in all_floors + all_edges + ([dead] if dead and dead.values else []):
        print(f"{r.label:<34} mean {r.mean:.3f}  min {r.min:.3f}  "
              f"max {r.max:.3f}  sd {r.sd:.4f}  fails {r.fails}")
    print(f"{'separation':<34} {gap:.3f} V")
    print(f"{'suggested threshold':<34} {threshold:.2f} V")
    print(f"{'suggested confirm samples':<34} {confirm}")
    if ceiling is not None:
        print(f"{'suggested plausible ceiling':<34} {suggested_ceiling:.2f} V")
    print("-" * 64)


# ---------------------------------------------------------------- main
def main() -> None:
    head("RaspTank2 cliff sensor calibration")
    print("  Stop the firmware first:  sudo systemctl stop rasptank")
    print("  (the BatteryMonitor thread shares this ADS1115's MUX)")

    probe = read_cliff()
    if probe is None:
        sys.exit(f"\n  {RED}ADS1115 at 0x48 not readable.{RESET} "
                 "Check the bus with: i2cdetect -y 1")
    try:
        with open(LOG_PATH, "w", encoding="utf-8") as handle:
            handle.write(f"cliff_cal.py run {time.strftime('%Y-%m-%d %H:%M:%S')}\n")
    except OSError as exc:
        warn(f"could not write {LOG_PATH}: {exc}")
    print(f"\n  Readings are saved to {LOG_PATH} as they are taken.")
    print(f"\n  A1 reads {probe:.3f} V right now.")
    if probe < 0.05:
        warn("~0 V — check the Sharp's 5 V, GND and signal wiring before continuing")

    dead = phase_disconnected()
    floors = phase_floors()
    edges = phase_edges()
    motors_result = phase_motors()
    verdict(floors, edges, motors_result, dead)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nAborted.")
