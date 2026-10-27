#!/usr/bin/env python3
"""
Teach the robot a new IR remote.

Walks through the actions you choose, asks you to press a button for each,
and writes the result to ~/.rasptank/ir_keymap.json. The firmware loads that
file at start-up, so swapping remotes never means editing code.

    python3 tools/ir_learn.py                 # the four drive keys + lights
    python3 tools/ir_learn.py --all           # every available action
    python3 tools/ir_learn.py --show          # print the current keymap
    python3 tools/ir_learn.py --clear         # back to built-in defaults

The firmware holds GPIO12 while it runs, so this stops the service first and
starts it again when finished.
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from rasptank.hal import ir  # noqa: E402

GREEN, YELLOW, RED, GREY, RESET = "\033[32m", "\033[33m", "\033[31m", "\033[90m", "\033[0m"
if not sys.stdout.isatty():
    GREEN = YELLOW = RED = GREY = RESET = ""

# A sensible starting set: drive plus the light modes.
BASIC = ["forward", "backward", "left", "right", "stop",
         "lights_breathe", "lights_police", "lights_rainbow", "lights_off"]

FRIENDLY = {
    "forward": "drive forward",
    "backward": "drive backward",
    "left": "steer left",
    "right": "steer right",
    "stop": "stop everything",
    "home": "return camera to home pose",
    "speed_up": "go faster",
    "speed_down": "go slower",
    "lights_toggle": "lights on/off",
    "lights_breathe": "lights: breathe",
    "lights_police": "lights: police",
    "lights_rainbow": "lights: rainbow",
    "lights_flow": "lights: flowing",
    "lights_off": "lights: off",
    "buzzer": "beep",
    "buzzer_tune": "play tune",
    "buzzer_alert": "alert tone",
    "buzzer_mute": "silence buzzer",
}


def service_running() -> bool:
    try:
        return subprocess.run(["systemctl", "is-active", "--quiet", "rasptank.service"],
                              timeout=5).returncode == 0
    except Exception:
        return False


def capture(receiver, timeout: float = 10.0):
    """Wait for a button, then wait for it to be released. Returns a code."""
    receiver.last_code = None
    deadline = time.time() + timeout
    while time.time() < deadline:
        if receiver.last_code is not None:
            code = receiver.last_code
            # Let the repeats finish so the next prompt does not catch them.
            quiet_until = time.time() + 0.6
            while time.time() < quiet_until:
                if receiver.last_code != code:
                    quiet_until = time.time() + 0.6
                receiver.last_code = code
                time.sleep(0.05)
            receiver.last_code = None
            return code
        time.sleep(0.02)
    return None


def main() -> int:
    parser = argparse.ArgumentParser(description="Learn an IR remote")
    parser.add_argument("--all", action="store_true", help="offer every action")
    parser.add_argument("--show", action="store_true", help="print the saved keymap")
    parser.add_argument("--clear", action="store_true", help="delete the saved keymap")
    args = parser.parse_args()

    path = ir.keymap_path()

    if args.show:
        mapping = ir.load_keymap()
        print(f"keymap file: {path}")
        if not mapping:
            print("  (empty)")
        for code, action in sorted(mapping.items()):
            print(f"  0x{code:03X}  {action}")
        return 0

    if args.clear:
        try:
            path.unlink()
            print(f"{GREEN}removed {path}{RESET} -- built-in defaults will be used")
        except FileNotFoundError:
            print("no saved keymap; already using the defaults")
        return 0

    stopped = False
    if service_running():
        print(f"{YELLOW}The firmware is running and holds GPIO12.{RESET}")
        reply = input("  Stop it while we learn the remote? [Y/n] ").strip().lower()
        if reply in ("", "y", "yes"):
            subprocess.run(["sudo", "systemctl", "stop", "rasptank.service"])
            time.sleep(1.5)
            stopped = True
        else:
            print("Cannot read the remote while the service holds the pin.")
            return 1

    receiver = ir.IrReceiver(keymap={})
    if not receiver.available:
        print(f"{RED}IR receiver unavailable: {receiver.error}{RESET}")
        return 1

    actions = ir.ACTIONS if args.all else BASIC
    print(f"\nPoint the remote at the HAT. For each item, press the button you want.")
    print(f"{GREY}Press Enter alone to skip an action, or Ctrl+C to stop early.{RESET}\n")

    mapping: dict[int, str] = {}
    try:
        for action in actions:
            label = FRIENDLY.get(action, action)
            try:
                choice = input(f"  {label:28s} press button (or Enter to skip): ")
            except EOFError:
                break
            if choice.strip():
                continue
            code = capture(receiver)
            if code is None:
                print(f"    {YELLOW}nothing received, skipped{RESET}")
                continue
            if code in mapping:
                print(f"    {YELLOW}0x{code:03X} already used for "
                      f"'{mapping[code]}' -- overwriting{RESET}")
            mapping[code] = action
            print(f"    {GREEN}0x{code:03X}{RESET} -> {action}")
    except KeyboardInterrupt:
        print("\n  stopped early")

    receiver.shutdown()

    if mapping:
        ir.save_keymap(mapping)
        print(f"\n{GREEN}Saved {len(mapping)} buttons to {path}{RESET}")
        for code, action in sorted(mapping.items()):
            print(f"  0x{code:03X}  {action}")
    else:
        print(f"\n{YELLOW}Nothing learned; the existing keymap is unchanged.{RESET}")

    if stopped:
        subprocess.run(["sudo", "systemctl", "start", "rasptank.service"])
        print(f"{GREEN}rasptank.service started again{RESET}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
