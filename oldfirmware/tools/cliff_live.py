#!/usr/bin/env python3
"""RaspTank2 -- live cliff sensor readout, for aiming the Sharp GP2Y0A21.

Reads ADS1115 A1 directly, five times a second, and prints the voltage,
a rough distance from the Sharp's datasheet curve, and a bar. Moves
nothing. Stop the firmware first -- it shares the ADC:

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/cliff_live.py
    sudo systemctl start rasptank

Aim for about 1.5-2.0 V on your darkest floor (a ~12-18 cm beam path), and
well under 0.8 V with the front over an edge. A reading that DROPS as you
bring something closer than ~8 cm is the fold-back zone: mount further away.
Ctrl+C to stop.
"""

import statistics
import time

from smbus2 import SMBus

ADDR = 0x48
MUX_A1 = 0xD3                    # single-ended A1, PGA +/-4.096 V, single shot
LSB_V = 4.096 / 32768.0
# GP2Y0A21 typical curve, white target: (volts, cm). Distances are rough:
# dark or shiny floors read lower, i.e. further away than they are.
CURVE = [(3.1, 7), (2.3, 10), (1.65, 15), (1.3, 20), (1.05, 25), (0.9, 30),
         (0.75, 40), (0.6, 50), (0.5, 60), (0.4, 80)]


def read(bus) -> float:
    bus.write_i2c_block_data(ADDR, 0x01, [MUX_A1, 0x83])
    time.sleep(0.01)
    raw = bus.read_i2c_block_data(ADDR, 0x00, 2)
    value = (raw[0] << 8) | raw[1]
    return (value - 0x10000 if value > 0x7FFF else value) * LSB_V


def distance_cm(volts: float) -> str:
    if volts >= CURVE[0][0]:
        return "<7 cm?"
    if volts <= CURVE[-1][0]:
        return ">80 cm"
    for (v1, d1), (v2, d2) in zip(CURVE, CURVE[1:]):
        if v2 <= volts <= v1:
            return f"~{d1 + (d2 - d1) * (v1 - volts) / (v1 - v2):.0f} cm"
    return "?"


def main() -> None:
    with SMBus(1) as bus:
        while True:
            samples = [read(bus) for _ in range(8)]
            volts = statistics.median(samples)
            spread = max(samples) - min(samples)
            bar = "#" * int(volts * 15)
            print(f"{volts:5.3f} V  {distance_cm(volts):>8}  spread {spread:.3f}  {bar}")
            time.sleep(0.1)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print()
