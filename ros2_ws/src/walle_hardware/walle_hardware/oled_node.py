"""
128x64 status display: IP (or the access point to join), battery, mode and
the front and rear ranges, so the robot is usable without a laptop.

Reads /battery, /range/front and /range/rear directly, and /walle/ui_state (published by
the web bridge: current mode and Wi-Fi summary). /oled/message
(std_msgs/String) shows a line of text for three seconds.
"""

from __future__ import annotations

import json
import math
import socket
import subprocess
import time

from sensor_msgs.msg import BatteryState
from std_msgs.msg import Bool, String, UInt8MultiArray
from rclpy.node import Node

from .drivers import i2c
from .drivers.oled import OledPanel
from .node_util import LATCHED, OK, WARN, StatusPublisher, declare, run, watch_power_mode

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:  # pragma: no cover
    Image = ImageDraw = ImageFont = None

class EspPanel:
    """The panel on the ESP32 sensor board: the same drawing, sent as a
    framebuffer through the esp32 node (/esp32/oled). The board flips it
    for the upside-down mounting itself."""

    width = 128
    height = 64
    available = True
    error = ""
    controller = "sh1106 on the ESP32"

    def __init__(self, node: Node) -> None:
        self.frame_pub = node.create_publisher(UInt8MultiArray, "/esp32/oled", 2)
        self.power_pub = node.create_publisher(Bool, "/esp32/oled_power", 2)

    def display(self, image) -> None:
        if image.mode != "1":
            image = image.convert("1")
        self.frame_pub.publish(UInt8MultiArray(data=list(OledPanel.pack(image))))

    def clear(self) -> None:
        if Image is not None:
            self.display(Image.new("1", (self.width, self.height), 0))

    def on(self) -> None:
        self.power_pub.publish(Bool(data=True))

    def off(self) -> None:
        self.power_pub.publish(Bool(data=False))


DEFAULTS = {"transport": "i2c",      # i2c = panel on the Pi; esp32 = on the sensor board
            "i2c_bus": 1, "address": 0x3C, "controller": "sh1106", "title": "Wall-E",
            "refresh_s": 1.0,
            "rotate_180": False}     # panel mounted upside down


def local_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.settimeout(0.2)
            probe.connect(("8.8.8.8", 80))
            return probe.getsockname()[0]
    except OSError:
        try:
            return subprocess.check_output(["hostname", "-I"], text=True).split()[0]
        except Exception:
            return "-"


class OledNode(Node):
    def __init__(self) -> None:
        super().__init__("oled")
        self.p = declare(self, DEFAULTS)
        if str(self.p.transport).lower() == "esp32":
            self.panel = EspPanel(self)
        else:
            i2c.configure(self.p.i2c_bus)
            self.panel = OledPanel(self.p.address, self.p.controller)
        self.font = ImageFont.load_default() if ImageFont else None
        self.battery = None
        self.distance = None
        self.rear = None
        self.ui_state: dict = {}
        self.message = ""
        self.message_until = 0.0
        self.status = StatusPublisher(self, self.panel.controller)
        self.create_subscription(BatteryState, "/battery", self._on_battery, 10)
        # The bumper distances from the esp32 node's status (2 Hz), not the
        # Range topics (27 Hz each): the screen redraws once a second, and 55
        # callbacks a second for it were ~10% of a core.
        self.create_subscription(String, "/sonar/status", self._on_sonar, LATCHED)
        self.create_subscription(String, "/walle/ui_state", self._on_ui, LATCHED)
        self.create_subscription(String, "/oled/message", self._on_message, 10)
        if self.panel.available:
            self.draw_timer = self.create_timer(self.p.refresh_s, self._draw)
            watch_power_mode(self, self._on_power)
        else:
            self.get_logger().info(f"OLED not shown: {self.panel.error}")
        self.create_timer(5.0, self._publish_status)

    def _on_power(self, sleeping: bool) -> None:
        if sleeping:
            self.draw_timer.cancel()
            self.panel.clear()
            self.panel.off()
        else:
            self.panel.on()
            self.draw_timer.reset()

    def _on_battery(self, msg: BatteryState) -> None:
        self.battery = msg

    def _on_sonar(self, msg: String) -> None:
        try:
            status = json.loads(msg.data)
        except ValueError:
            return

        def cm(side: dict | None):
            # inf = nothing in range, nan = no data, "err" = the sensor reports a fault
            side = side or {}
            if side.get("distance") is not None:
                return float(side["distance"])
            fault = str(side.get("fault", ""))
            if fault.startswith("no echo"):
                return math.inf
            return "err" if fault and not fault.startswith("no reading") else math.nan
        self.distance, self.rear = cm(status.get("front")), cm(status.get("rear"))

    def _on_ui(self, msg: String) -> None:
        try:
            self.ui_state = json.loads(msg.data)
        except ValueError:
            pass

    def _on_message(self, msg: String) -> None:
        self.message = msg.data
        self.message_until = time.monotonic() + 3.0

    def _draw(self) -> None:
        image = Image.new("1", (self.panel.width, self.panel.height), 0)
        draw = ImageDraw.Draw(image)
        text = lambda xy, s: draw.text(xy, s[:21], font=self.font, fill=255)  # noqa: E731
        text((0, 0), self.p.title)
        mode = str(self.ui_state.get("mode", "manual"))
        mode = "manual" if mode == "none" else mode
        room = 128 - draw.textlength(self.p.title, font=self.font) - 4
        while mode and draw.textlength(mode, font=self.font) > room:
            mode = mode[:-1]
        draw.text((128 - draw.textlength(mode, font=self.font), 0), mode,
                  font=self.font, fill=255)
        draw.line((0, 11, 127, 11), fill=255)
        if time.monotonic() < self.message_until:
            text((0, 16), self.message)
            self._show(image)
            return

        # On the access point the IP is fixed and useless, so show the AP
        # name instead -- that is what you need to connect.
        wifi = self.ui_state.get("wifi") or {}
        if wifi.get("ap_active"):
            text((0, 15), f"AP  {wifi.get('ap_ssid', '-')}")
            text((0, 27), f"    {wifi.get('ap_address', '-')}")
        else:
            text((0, 15), f"IP  {local_ip()}")
            ssid = wifi.get("ssid") or ""
            text((0, 27), f"NET {ssid}" if ssid else f"NET {wifi.get('mode', '-')}")

        volts = self.battery.voltage if self.battery else 0.0
        percent = int(round(self.battery.percentage * 100)) if self.battery else 0
        text((0, 39), f"Bat {volts:.2f}V {percent}%")
        def show(cm):
            if isinstance(cm, str):
                return cm
            if cm is None or math.isnan(cm):
                return "-"                          # no data: sensor silent
            return ">2m" if math.isinf(cm) else f"{cm:.0f}cm"
        front, rear = show(self.distance), show(self.rear)
        text((0, 51), f"Fwd {front}  Rear {rear}")       # 21 chars at 200 cm
        draw.rectangle((104, 39, 126, 49), outline=255, fill=0)
        fill = int(21 * max(0, min(100, percent)) / 100)
        if fill:
            draw.rectangle((105, 40, 105 + fill, 48), outline=255, fill=255)
        self._show(image)

    def _show(self, image) -> None:
        if self.p.rotate_180:
            image = image.rotate(180)
        self.panel.display(image)

    def _publish_status(self) -> None:
        self.status.publish({"available": self.panel.available, "error": self.panel.error,
                             "controller": self.panel.controller},
                            OK if self.panel.available else WARN, self.panel.error or "ok")

    def shutdown(self) -> None:
        self.panel.clear()
        self.panel.off()


def main(args=None) -> None:
    run(OledNode, args)


if __name__ == "__main__":
    main()
