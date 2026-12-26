"""Calibrate the ACS712 pack-current sensor on ADS1115 A3.

Follows the old firmware's wiring note (Current Sensor Wiring.md, in git history):
measure the real zero instead of trusting the datasheet's 2.5 V, then plug
in only the charger to learn which sign means "charging".

    ros2 run walle_tools current_cal --variant 5 --r1 10000 --r2 20000

--variant is the ACS712 rating in amps (5, 20 or 30). --r1 is the divider
resistor from the sensor's OUT to the ADC pin, --r2 from the ADC pin to
ground. Saves zero_v, volts_per_amp and charge_sign to calibration.json;
restart the robot afterwards and the console shows charging / on battery.
"""

from __future__ import annotations

import argparse
import statistics
import sys

from walle_hardware import calibration

from .common import ask, finish, start

SENSITIVITY_V_PER_A = {5: 0.185, 20: 0.100, 30: 0.066}
IDLE_OUT_V = 2.5          # ACS712 output at zero current, nominally VCC/2


def sample(node, seconds: float = 3.0) -> float | None:
    readings = [s.get("battery", {}).get("current_pin_v")
                for s in node.record("/power/status", seconds)]
    readings = [r for r in readings if r is not None]
    return statistics.median(readings) if readings else None


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--variant", type=int, choices=sorted(SENSITIVITY_V_PER_A), required=True)
    parser.add_argument("--r1", type=float, required=True, help="OUT -> ADC pin, ohms")
    parser.add_argument("--r2", type=float, required=True, help="ADC pin -> ground, ohms")
    args = parser.parse_args()
    ratio = args.r2 / (args.r1 + args.r2)
    volts_per_amp = SENSITIVITY_V_PER_A[args.variant] * ratio
    expected_zero = IDLE_OUT_V * ratio
    print(f"  divider ratio {ratio:.3f}: expect ~{expected_zero:.2f} V at zero current, "
          f"{volts_per_amp * 1000:.1f} mV per amp")

    node = start("current_cal")
    node.watch_status("power")
    if node.wait_for("/power/status") is None:
        finish(node)
        sys.exit("  no /power/status -- is the robot stack running?")

    ask("\n  1/2  Make sure NO current flows through the sensor: charger unplugged and\n"
        "       nothing drawing from the pack (robot load off). Press Enter.")
    zero = sample(node)
    if zero is None:
        finish(node)
        sys.exit("  no A3 readings -- is current.enabled true in walle.yaml?")
    print(f"  zero reads {zero:.4f} V (expected ~{expected_zero:.2f})")
    if abs(zero - expected_zero) > 0.25 * expected_zero:
        print("  WARNING: far from the expected zero. Check the ACS712 has 5 V on VCC, the")
        print("  divider values, and that OUT goes to the top of the divider.")
        if ask("  Continue anyway? [y/N] ").lower() != "y":
            finish(node)
            return

    ask("\n  2/2  Plug in ONLY the charger (robot off) and press Enter.")
    charging = sample(node)
    finish(node)
    if charging is None:
        sys.exit("  no readings")
    amps = (charging - zero) / volts_per_amp
    print(f"  with the charger: {charging:.4f} V -> {abs(amps):.2f} A")
    if abs(amps) < 0.1:
        sys.exit("  no measurable charge current -- is the charger on and the pack not full?")
    sign = 1.0 if amps > 0 else -1.0
    print(f"  charging makes the reading go {'UP' if sign > 0 else 'DOWN'}")

    if ask("\n  Save it? [y/N] ").lower() == "y":
        path = calibration.update("current", {"zero_v": round(zero, 4),
                                              "volts_per_amp": round(volts_per_amp, 5),
                                              "charge_sign": sign})
        print(f"  saved to {path}\n  restart to use it:  sudo systemctl restart walle")


if __name__ == "__main__":
    main()
