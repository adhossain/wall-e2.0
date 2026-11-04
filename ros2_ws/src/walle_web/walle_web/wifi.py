"""
Wi-Fi fallback access point.

If the robot cannot reach a known network, it starts its own open access
point so you can still reach the web console and fix the settings -- no
HDMI, no keyboard.

Everything goes through NetworkManager's `nmcli`, which is what Raspberry
Pi OS Trixie uses. Two details worth knowing:

  * The AP runs on the same `wlan0` radio, so the robot cannot be an access
    point and a client at the same time. Joining a network tears the AP down.
  * The AP is deliberately open (no password) because its whole purpose is
    recovery when you have nothing else to hand. It is also therefore an
    open door: keep it off unless it is needed, which is why it only starts
    after a real connection attempt fails, and stops as soon as you join a
    network.
"""

from __future__ import annotations

import logging
import subprocess
import threading
import time

from . import config

log = logging.getLogger(__name__)

AP_CONNECTION = "walle-ap"
VALID_MODES = ("auto", "ap", "client")


def ap_password() -> str | None:
    """The AP password, or None for an open AP.

    WPA2-PSK accepts 8-63 characters. Anything shorter makes NetworkManager
    refuse to start the AP, which would leave the robot with no network at
    all -- exactly when you need it most -- so an invalid value falls back to
    a known-good one rather than failing silently.
    """
    password = getattr(config, "AP_PASSWORD", None)
    if password is None:
        return None
    password = str(password)
    if 8 <= len(password) <= 63:
        return password
    fallback = str(getattr(config, "AP_PASSWORD_FALLBACK", "walle-2.0"))
    log.warning(
        "AP_PASSWORD is %d characters; WPA2 needs 8-63. Using AP_PASSWORD_FALLBACK "
        "instead so the access point still starts.", len(password))
    return fallback if 8 <= len(fallback) <= 63 else None


def mode_file():
    return config.CONFIG_DIR / "wifi_mode"


def load_mode() -> str:
    """Saved mode wins over config, so the console can change it for good."""
    try:
        value = mode_file().read_text(encoding="utf-8").strip().lower()
    except OSError:
        value = ""
    if value in VALID_MODES:
        return value
    configured = str(getattr(config, "WIFI_MODE", "auto")).lower()
    return configured if configured in VALID_MODES else "auto"


def save_mode(mode: str) -> None:
    config.CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    mode_file().write_text(mode, encoding="utf-8")


def _run(args, timeout: float = 25.0):
    """Run a command, never raise. Returns (ok, stdout)."""
    try:
        proc = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
        return proc.returncode == 0, (proc.stdout or "") + (proc.stderr or "")
    except (OSError, subprocess.TimeoutExpired) as exc:
        return False, str(exc)


def nmcli_available() -> bool:
    ok, _ = _run(["nmcli", "--version"], timeout=5)
    return ok


class WifiManager(threading.Thread):
    daemon = True

    def __init__(self) -> None:
        super().__init__(name="wifi")
        self.iface = config.WIFI_INTERFACE
        self.wanted = load_mode()    # "auto", "ap" or "client"
        self.password = ap_password()
        self.mode = "unknown"        # "client", "ap", "down"
        self.ssid = ""
        self.ap_active = False
        self.detail = "starting"
        self.available = nmcli_available()
        self._running = True
        self._manual_hold_until = 0.0

    # -- state -------------------------------------------------------------
    def current_ssid(self) -> str:
        ok, out = _run(["nmcli", "-t", "-f", "ACTIVE,SSID", "dev", "wifi"], timeout=10)
        if not ok:
            return ""
        for line in out.splitlines():
            if line.startswith("yes:"):
                return line.split(":", 1)[1]
        return ""

    def networkd_status(self) -> tuple[bool, str]:
        """(connected, ssid) from systemd-networkd, for Ubuntu server images
        that use netplan + networkd instead of NetworkManager."""
        ok, out = _run(["networkctl", "status", self.iface], timeout=10)
        if not ok:
            return False, ""
        ssid = ""
        connected = False
        for line in out.splitlines():
            key, _, value = line.strip().partition(": ")
            if key == "Wi-Fi access point":
                # "FutureTech (e4:fa:c4:ba:ec:64)" -- drop the BSSID
                ssid = value.rsplit(" (", 1)[0].strip()
            elif key == "State":
                connected = value.startswith("routable")
        return connected, ssid

    def is_connected(self) -> bool:
        """Associated with a network that is not our own AP."""
        ok, out = _run(["nmcli", "-t", "-f", "DEVICE,STATE,CONNECTION", "dev"], timeout=10)
        if not ok:
            return False
        for line in out.splitlines():
            parts = line.split(":")
            if len(parts) >= 3 and parts[0] == self.iface:
                return parts[1] == "connected" and parts[2] != AP_CONNECTION
        return False

    def scan(self) -> list[dict]:
        """Nearby networks, strongest first, deduplicated by SSID."""
        _run(["nmcli", "dev", "wifi", "rescan"], timeout=20)
        time.sleep(1.5)
        ok, out = _run(
            ["nmcli", "-t", "-f", "SSID,SIGNAL,SECURITY", "dev", "wifi", "list"], timeout=20
        )
        if not ok:
            return []
        seen: dict[str, dict] = {}
        for line in out.splitlines():
            # SSIDs can contain escaped colons, so split from the right.
            parts = line.rsplit(":", 2)
            if len(parts) != 3:
                continue
            ssid = parts[0].replace("\\:", ":").strip()
            if not ssid or ssid == config.AP_SSID:
                continue
            try:
                signal = int(parts[1])
            except ValueError:
                signal = 0
            entry = {"ssid": ssid, "signal": signal,
                     "secure": bool(parts[2].strip()) and parts[2].strip() != "--"}
            if ssid not in seen or signal > seen[ssid]["signal"]:
                seen[ssid] = entry
        return sorted(seen.values(), key=lambda e: -e["signal"])

    def saved_networks(self) -> list[str]:
        ok, out = _run(["nmcli", "-t", "-f", "NAME,TYPE", "connection", "show"], timeout=10)
        if not ok:
            return []
        names = []
        for line in out.splitlines():
            parts = line.rsplit(":", 1)
            if len(parts) == 2 and "wireless" in parts[1] and parts[0] != AP_CONNECTION:
                names.append(parts[0])
        return names

    # -- actions -----------------------------------------------------------
    def connect(self, ssid: str, password: str | None = None) -> tuple[bool, str]:
        """Join a network. Drops the AP first, and brings it back on failure."""
        if not ssid:
            return False, "no network name given"
        self._manual_hold_until = time.monotonic() + 60
        was_ap = self.ap_active
        if was_ap:
            self.stop_ap()
            time.sleep(1.5)

        args = ["nmcli", "dev", "wifi", "connect", ssid, "ifname", self.iface]
        if password:
            args += ["password", password]
        ok, out = _run(args, timeout=45)

        if ok and self.is_connected():
            self.detail = f"connected to {ssid}"
            log.info(self.detail)
            return True, self.detail

        message = out.strip().splitlines()[-1] if out.strip() else "connection failed"
        log.warning("wifi connect to %s failed: %s", ssid, message)
        if was_ap or not self.is_connected():
            # Never strand the robot: put the AP back so you can retry.
            self.start_ap()
        return False, message

    def forget(self, name: str) -> bool:
        ok, _ = _run(["nmcli", "connection", "delete", name], timeout=15)
        return ok

    def start_ap(self) -> bool:
        if not self.available:
            return False
        _run(["nmcli", "connection", "delete", AP_CONNECTION], timeout=15)
        args = [
            "nmcli", "connection", "add",
            "type", "wifi", "ifname", self.iface, "con-name", AP_CONNECTION,
            "autoconnect", "no", "ssid", config.AP_SSID,
            "802-11-wireless.mode", "ap",
            "802-11-wireless.band", "bg",
            "ipv4.method", "shared",
            "ipv4.addresses", f"{config.AP_ADDRESS}/24",
        ]
        if self.password:
            args += [
                "wifi-sec.key-mgmt", "wpa-psk",
                "wifi-sec.proto", "rsn",
                "wifi-sec.pairwise", "ccmp",
                "wifi-sec.group", "ccmp",
                "wifi-sec.psk", self.password,
            ]
        ok, out = _run(args, timeout=25)
        if not ok:
            log.warning("could not define access point: %s", out.strip())
            return False
        ok, out = _run(["nmcli", "connection", "up", AP_CONNECTION], timeout=35)
        if ok:
            self.ap_active = True
            self.mode = "ap"
            lock = "WPA2" if self.password else "open"
            self.detail = (f"access point '{config.AP_SSID}' ({lock}) at "
                           f"http://{config.AP_ADDRESS}:{config.HTTP_PORT}")
            log.info(self.detail)
            return True
        log.warning("could not start access point: %s", out.strip())
        return False

    def stop_ap(self) -> bool:
        ok, _ = _run(["nmcli", "connection", "down", AP_CONNECTION], timeout=20)
        self.ap_active = False
        return ok

    def set_mode(self, mode: str) -> tuple[bool, str]:
        """Change between auto / ap / client and act on it straight away."""
        mode = str(mode).lower()
        if mode not in VALID_MODES:
            return False, f"unknown mode '{mode}'"
        self.wanted = mode
        save_mode(mode)
        self._manual_hold_until = 0.0        # let the loop apply it now
        if mode == "ap" and not self.ap_active:
            self.start_ap()
        elif mode == "client" and self.ap_active:
            self.stop_ap()
        log.info("wifi mode set to %s", mode)
        return True, mode

    def known_network_in_range(self) -> bool:
        """Is any saved network visible right now?

        This is what makes 'auto' quick outdoors: no known SSID in the scan
        means there is nothing to wait for, so the AP can start immediately
        instead of burning through the failure count.
        """
        saved = {name.lower() for name in self.saved_networks()}
        if not saved:
            return False
        return any(entry["ssid"].lower() in saved for entry in self.scan())

    def status(self) -> dict:
        return {
            "available": self.available,
            "mode": self.mode,
            "ssid": self.ssid,
            "ap_active": self.ap_active,
            "ap_ssid": config.AP_SSID,
            "ap_address": config.AP_ADDRESS,
            "ap_secured": bool(self.password),
            "ap_password": self.password or "",
            "wanted": self.wanted,
            "detail": self.detail,
        }

    # -- loop --------------------------------------------------------------
    def run(self) -> None:
        if not self.available:
            log.info("nmcli not available; Wi-Fi fallback disabled, "
                     "reporting the network from networkd")
            while self._running:
                connected, self.ssid = self.networkd_status()
                self.mode = "client" if connected else "down"
                self.detail = (f"connected to {self.ssid}" if connected and self.ssid
                               else "connected" if connected else "no network")
                self.detail += " (nmcli not available; AP fallback disabled)"
                time.sleep(config.AP_CHECK_INTERVAL_S)
            return
        if not config.AP_FALLBACK_ENABLED:
            self.detail = "fallback disabled in config"
            return

        # Give the normal connection a chance before doing anything drastic.
        time.sleep(config.AP_STARTUP_GRACE_S)
        failures = 0

        while self._running:
            if time.monotonic() < self._manual_hold_until:
                time.sleep(2)
                continue

            # "ap": stay an access point regardless of what is in range.
            if self.wanted == "ap":
                self.mode = "ap"
                if not self.ap_active:
                    self.detail = "access point mode"
                    self.start_ap()
                time.sleep(config.AP_CHECK_INTERVAL_S)
                continue

            if self.is_connected():
                failures = 0
                self.ssid = self.current_ssid()
                self.mode = "client"
                self.detail = f"connected to {self.ssid}" if self.ssid else "connected"
                if self.ap_active:
                    log.info("network back, stopping access point")
                    self.stop_ap()
                time.sleep(config.AP_CHECK_INTERVAL_S)
                continue

            # Not connected.
            failures += 1
            self.mode = "ap" if self.ap_active else "down"

            if self.wanted == "client":
                self.detail = f"no network ({failures}); AP disabled by mode"
                time.sleep(config.AP_CHECK_INTERVAL_S)
                continue

            if not self.ap_active:
                # Outdoors, none of the saved networks will be in the scan, so
                # there is no point waiting out the failure count.
                nothing_known = False
                if config.AP_SCAN_FOR_KNOWN:
                    try:
                        nothing_known = not self.known_network_in_range()
                    except Exception:
                        nothing_known = False

                if nothing_known:
                    self.detail = "no known network in range"
                    log.info("no saved network in range, starting access point")
                    self.start_ap()
                elif failures >= config.AP_FAIL_CHECKS:
                    self.detail = f"no network ({failures})"
                    log.info("no network after %s checks, starting access point", failures)
                    self.start_ap()
                else:
                    self.detail = f"no network ({failures})"
            time.sleep(config.AP_CHECK_INTERVAL_S)

    def shutdown(self) -> None:
        self._running = False


_manager: WifiManager | None = None
_lock = threading.Lock()


def manager() -> WifiManager:
    global _manager
    with _lock:
        if _manager is None:
            item = WifiManager()
            item.start()
            _manager = item
    return _manager
