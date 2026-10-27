#!/usr/bin/env python3
"""
Buzzer diagnostic for Adeept Robot HAT V3.

The buzzer is a passive type on GPIO18, driven through R29 (1K) into Q2
(44H11 transistor), with the buzzer between 5V and the collector. Passive
means it needs an alternating signal — a steady high produces silence.

Three independent methods, so a failure in one doesn't look like dead
hardware.
"""

import sys
import time

PIN = 18


def method_lgpio_swept():
    """lgpio PWM, claiming the pin first and checking every return code."""
    print("\n--- Method 1: lgpio PWM, frequency sweep ---")
    try:
        import lgpio
    except ImportError:
        print("  lgpio not available, skipping")
        return

    h = lgpio.gpiochip_open(0)

    # This is the step the one-liner version omits. Without it tx_pwm
    # returns a negative error and nothing is driven.
    rc = lgpio.gpio_claim_output(h, PIN, 0)
    print(f"  gpio_claim_output -> {rc}  ({'ok' if rc == 0 else 'FAILED'})")
    if rc != 0:
        print("  Pin is busy. Is the rasptank service running?")
        print("    sudo systemctl stop rasptank")
        lgpio.gpiochip_close(h)
        return

    # Passive buzzers are sharply resonant, typically 2-4 kHz. Well off
    # resonance they are very quiet, which can read as "not working".
    for freq in (500, 1000, 1500, 2000, 2500, 3000, 3500, 4000, 5000):
        rc = lgpio.tx_pwm(h, PIN, freq, 50)
        status = "ok" if rc >= 0 else f"ERROR {rc}"
        print(f"  {freq:5d} Hz  -> {status}")
        time.sleep(0.6)
        lgpio.tx_pwm(h, PIN, 0, 0)
        time.sleep(0.15)

    lgpio.gpio_free(h, PIN)
    lgpio.gpiochip_close(h)
    print("  Sweep finished. Which frequency was loudest?")


def method_bitbang():
    """Raw software toggle. Slower and jittery, but depends on nothing."""
    print("\n--- Method 2: raw bit-bang at 2 kHz ---")
    try:
        import lgpio
    except ImportError:
        print("  lgpio not available, skipping")
        return

    h = lgpio.gpiochip_open(0)
    rc = lgpio.gpio_claim_output(h, PIN, 0)
    if rc != 0:
        print(f"  Could not claim pin ({rc}), skipping")
        lgpio.gpiochip_close(h)
        return

    half = 1.0 / (2 * 2000)  # 2 kHz square wave
    end = time.time() + 1.5
    while time.time() < end:
        lgpio.gpio_write(h, PIN, 1)
        time.sleep(half)
        lgpio.gpio_write(h, PIN, 0)
        time.sleep(half)

    lgpio.gpio_free(h, PIN)
    lgpio.gpiochip_close(h)
    print("  Done — Python timing is imprecise, so expect a rough tone.")


def method_gpiozero():
    """Adeept's own approach, from their 09_Buzzer.py example."""
    print("\n--- Method 3: gpiozero TonalBuzzer (Adeept's method) ---")
    try:
        from gpiozero import TonalBuzzer
    except ImportError:
        print("  gpiozero not available, skipping")
        return

    try:
        tb = TonalBuzzer(PIN)
    except Exception as e:
        print(f"  Could not open: {e}")
        print("  If the pin is busy:  sudo systemctl stop rasptank")
        return

    for note in ("A4", "C5", "E5", "A5"):
        print(f"  playing {note}")
        tb.play(note)
        time.sleep(0.5)
    tb.stop()
    tb.close()
    print("  Done.")


def check_static():
    """
    A passive buzzer makes no sound on a steady level. If you hear a click
    on each transition, the transistor and buzzer are fine and only the
    drive signal is wrong.
    """
    print("\n--- Method 4: static level click test ---")
    try:
        import lgpio
    except ImportError:
        print("  lgpio not available, skipping")
        return

    h = lgpio.gpiochip_open(0)
    rc = lgpio.gpio_claim_output(h, PIN, 0)
    if rc != 0:
        print(f"  Could not claim pin ({rc}), skipping")
        lgpio.gpiochip_close(h)
        return

    print("  Listen closely for faint clicks...")
    for _ in range(5):
        lgpio.gpio_write(h, PIN, 1)
        time.sleep(0.4)
        lgpio.gpio_write(h, PIN, 0)
        time.sleep(0.4)

    lgpio.gpio_free(h, PIN)
    lgpio.gpiochip_close(h)
    print("  Clicks heard = buzzer and transistor are alive, drive signal is the issue.")
    print("  Total silence = wiring, transistor, or buzzer fault.")


if __name__ == "__main__":
    print("Buzzer test — GPIO18, passive buzzer via Q2 transistor")
    print("Stop the service first if it holds the pin:  sudo systemctl stop rasptank")

    methods = {
        "1": method_lgpio_swept,
        "2": method_bitbang,
        "3": method_gpiozero,
        "4": check_static,
    }

    if len(sys.argv) > 1 and sys.argv[1] in methods:
        methods[sys.argv[1]]()
    else:
        for fn in methods.values():
            try:
                fn()
            except KeyboardInterrupt:
                break
            except Exception as e:
                print(f"  raised: {e}")
