"""
Automatic night vision.

Uses the camera image itself as the light meter, so no extra photoresistor
is needed. That creates one trap worth naming: switching the illuminator on
brightens the very scene being measured, which would immediately satisfy the
"it is light now" test and switch it off again. Left alone that oscillates
once a second and is unusable.

Three guards prevent it:

  * separate on and off thresholds (NIGHT_ON_LUMA well below NIGHT_OFF_LUMA)
  * a dwell period -- the condition must hold continuously, not just once
  * a minimum hold time in each state before any change is considered

Manual override wins over all of it until you hand control back to auto.
"""

from __future__ import annotations

import logging
import threading
import time

from . import config
from .hal import gpio_devices

log = logging.getLogger(__name__)


class NightVision(threading.Thread):
    daemon = True

    def __init__(self, camera) -> None:
        super().__init__(name="nightvision")
        self.camera = camera
        self.lamp = gpio_devices.illuminator()
        self.auto = bool(config.NIGHT_AUTO)
        self.reason = "starting"
        self._running = True
        self._changed_at = 0.0
        self._since = None          # when the current candidate state began
        self._candidate = None

    # -- control -----------------------------------------------------------
    def set_auto(self, enabled: bool) -> None:
        self.auto = bool(enabled)
        self._candidate = None
        self._since = None
        self.reason = "auto" if enabled else "manual"

    def set_manual(self, on: bool) -> bool:
        """Force the illuminator on or off and leave automatic mode."""
        self.auto = False
        ok = self._apply(on)
        self.reason = f"manual {'on' if on else 'off'}"
        return ok

    def _apply(self, on: bool) -> bool:
        if on == self.lamp.on:
            return True
        if not self.lamp.set(on):
            return False
        self._changed_at = time.monotonic()
        # Under IR the scene is monochrome; in daylight a NoIR sensor needs
        # fixed gains or everything looks pink.
        try:
            self.camera.set_daylight_balance(not on)
        except Exception as exc:
            log.debug("white balance switch failed: %s", exc)
        log.info("IR illuminator %s", "on" if on else "off")
        return True

    def status(self) -> dict:
        return {
            "available": self.lamp.available,
            "on": self.lamp.on,
            "auto": self.auto,
            "luma": None if self.camera.luma is None else round(self.camera.luma, 1),
            "reason": self.reason,
            "error": self.lamp.error,
        }

    # -- loop --------------------------------------------------------------
    def run(self) -> None:
        if not self.lamp.available:
            log.info("night vision inactive: %s", self.lamp.error)
            return
        while self._running:
            time.sleep(0.5)
            if not self.auto:
                continue
            luma = self.camera.luma
            if luma is None:
                self.reason = "no image"
                continue

            now = time.monotonic()
            if now - self._changed_at < config.NIGHT_MIN_HOLD_S:
                self.reason = f"holding ({luma:.0f})"
                continue

            if not self.lamp.on and luma < config.NIGHT_ON_LUMA:
                want = True
            elif self.lamp.on and luma > config.NIGHT_OFF_LUMA:
                want = False
            else:
                self._candidate = None
                self._since = None
                self.reason = f"steady ({luma:.0f})"
                continue

            # The condition must hold for the whole dwell window.
            if self._candidate != want:
                self._candidate = want
                self._since = now
            elapsed = now - (self._since or now)
            if elapsed >= config.NIGHT_DWELL_S:
                self._apply(want)
                self._candidate = None
                self._since = None
                self.reason = f"auto {'on' if want else 'off'} ({luma:.0f})"
            else:
                remaining = config.NIGHT_DWELL_S - elapsed
                self.reason = f"{'dark' if want else 'light'} {remaining:.0f}s ({luma:.0f})"

    def shutdown(self) -> None:
        self._running = False
        try:
            self.lamp.set(False)
        except Exception:
            pass
