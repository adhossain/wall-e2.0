#!/usr/bin/env python3
"""RaspTank2 -- steering servo check and calibration (task T-093d).

Moves ONLY the steering servo on config.STEER_CHANNEL. Never touches the
drive motors. Stop the firmware first so the two don't share the PCA9685:

    sudo systemctl stop rasptank
    ~/rasptank2-trixie/.venv/bin/python ~/steer_cal.py
    sudo systemctl start rasptank

Commands (type, then Enter):
    c          go to the configured centre pulse
    + / -      10 us step          ++ / --   50 us step
    1500       go to that pulse (clamped to 900..2100 us)
    q          centre and quit
    x          quit and LEAVE the wheels at this angle (for drive tests)

Find the pulse where the wheels point straight, then step toward each stop
and back off as soon as the servo strains or buzzes. Write down:
    centre pulse, left-lock pulse, right-lock pulse,
    and the wheel angle at each lock if you can measure it.
"""

import sys
from pathlib import Path

sys.path.insert(0, str(Path.home() / "rasptank2-trixie"))

from rasptank import config  # noqa: E402
from rasptank.hal import pca9685  # noqa: E402

LOW_US, HIGH_US = 900, 2100
STEPS = {"+": 10, "-": -10, "++": 50, "--": -50}


def main() -> None:
    config.load_calibration()   # start from the pulses saved in the web UI
    channel = config.STEER_CHANNEL
    if channel is None:
        sys.exit("STEER_CHANNEL is not set in config.py")
    pwm = pca9685.device()
    pulse = float(config.STEER_CENTER_US)
    print(f"steering on PCA channel {channel}; going to centre, {pulse:.0f} us")
    print("longer pulse should steer LEFT (Hiwonder convention) -- note if not")
    pwm.set_pulse_us(channel, pulse)
    hold = False
    try:
        while True:
            cmd = input(f"[{pulse:.0f} us] > ").strip()
            if cmd == "q":
                break
            if cmd == "x":
                hold = True
                break
            if cmd == "c":
                pulse = float(config.STEER_CENTER_US)
            elif cmd in STEPS:
                pulse += STEPS[cmd]
            else:
                try:
                    pulse = float(cmd)
                except ValueError:
                    print("  c, +, -, ++, --, a pulse in us, q or x")
                    continue
            pulse = max(LOW_US, min(HIGH_US, pulse))
            pwm.set_pulse_us(channel, pulse)
    except (KeyboardInterrupt, EOFError):
        print()
    finally:
        if hold:
            # The firmware's startup leaves channel outputs alone, so this
            # survives starting it. Its shutdown centres the wheels again.
            print(f"left holding {pulse:.0f} us")
        else:
            pwm.set_pulse_us(channel, config.STEER_CENTER_US)
            print(f"centred at {config.STEER_CENTER_US} us")


if __name__ == "__main__":
    main()
