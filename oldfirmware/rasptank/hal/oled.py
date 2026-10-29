"""
SSD1306 128x64 status display.

Written directly against SMBus rather than pulling in luma.oled or
Blinka. The panel is optional -- if nothing answers at 0x3C the rest of
the robot carries on without it.
"""

from __future__ import annotations

import logging
import threading
import time

from . import i2c
from .. import config

log = logging.getLogger(__name__)

try:
    from PIL import Image, ImageDraw, ImageFont
except ImportError:  # pragma: no cover
    Image = ImageDraw = ImageFont = None

# Two controllers are sold under the same "0.96/1.3 inch I2C OLED" label and
# both answer at 0x3C, so the driver supports each and picks one from config.
#
#   SSD1306  128x128 RAM, 128 wide panel. Supports horizontal addressing
#            mode (0x20/0x00), so a frame can be streamed in one run.
#   SH1106   132x64 RAM but a 128 wide panel, so the visible area starts at
#            column 2. Has NO addressing-mode command -- writing 0x20 is
#            ignored, and each page must be positioned by hand. Sending
#            SSD1306-style frames to one leaves the RAM uninitialised, which
#            shows up as a screen full of random noise.
_INIT_SSD1306 = [
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0x8D, 0x14,
    0x20, 0x00, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0xCF, 0xD9, 0xF1,
    0xDB, 0x40, 0xA4, 0xA6, 0x2E, 0xAF,
]

_INIT_SH1106 = [
    0xAE, 0xD5, 0x80, 0xA8, 0x3F, 0xD3, 0x00, 0x40, 0xAD, 0x8B,
    0x32, 0xA1, 0xC8, 0xDA, 0x12, 0x81, 0x80, 0xD9, 0x1F,
    0xDB, 0x40, 0xA4, 0xA6, 0xAF,
]


class OledPanel:
    """SSD1306 or SH1106 128x64 panel on I2C."""

    width = 128
    height = 64

    def __init__(self, address: int = config.OLED_ADDRESS,
                 controller: str | None = None) -> None:
        self.address = address
        self.available = False
        self.error = ""
        self.controller = (controller or getattr(config, "OLED_CONTROLLER", "ssd1306")).lower()
        if self.controller not in ("ssd1306", "sh1106"):
            self.controller = "ssd1306"
        # SH1106 RAM is 132 wide but only 128 is visible, offset by 2.
        self.column_offset = 2 if self.controller == "sh1106" else 0

        if not config.OLED_ENABLED:
            self.error = "disabled in config"
            return
        if Image is None:
            self.error = "python3-pil not installed"
            return

        sequence = _INIT_SH1106 if self.controller == "sh1106" else _INIT_SSD1306
        # No probe first: these panels are write-only and NACK reads, so they
        # would always look absent. Attempt the init instead. At boot the bus
        # can take a moment to settle, so retry once.
        for attempt in range(2):
            try:
                for command in sequence:
                    i2c.write_byte_data(self.address, 0x00, command)
                self.available = True
                self.clear()
                return
            except OSError:
                if attempt == 0:
                    time.sleep(0.3)
        self.error = f"no display at 0x{address:02X}"

    def _command(self, *values: int) -> None:
        for value in values:
            i2c.write_byte_data(self.address, 0x00, value)

    @staticmethod
    def _pack(image) -> bytearray:
        """Image -> one byte per 8 vertical pixels, page-major."""
        pixels = image.load()
        width, height = image.size
        buffer = bytearray(width * height // 8)
        for page in range(height // 8):
            base = page * width
            for x in range(width):
                byte = 0
                for bit in range(8):
                    if pixels[x, page * 8 + bit]:
                        byte |= 1 << bit
                buffer[base + x] = byte
        return buffer

    def display(self, image) -> None:
        if not self.available:
            return
        if image.mode != "1":
            image = image.convert("1")
        buffer = self._pack(image)
        try:
            if self.controller == "sh1106":
                self._write_sh1106(buffer)
            else:
                self._write_ssd1306(buffer)
        except OSError as exc:
            log.debug("OLED write failed: %s", exc)
            self.available = False
            self.error = str(exc)

    def _write_ssd1306(self, buffer) -> None:
        self._command(0x21, 0, self.width - 1, 0x22, 0, self.height // 8 - 1)
        for offset in range(0, len(buffer), 16):
            i2c.write_block(self.address, 0x40, buffer[offset:offset + 16])

    def _write_sh1106(self, buffer) -> None:
        # No addressing mode on this controller: set page and column for each
        # of the eight pages, then stream that page's 128 bytes.
        for page in range(self.height // 8):
            self._command(
                0xB0 + page,                              # page address
                0x00 | (self.column_offset & 0x0F),       # lower column
                0x10 | (self.column_offset >> 4),         # upper column
            )
            start = page * self.width
            row = buffer[start:start + self.width]
            for offset in range(0, len(row), 16):
                i2c.write_block(self.address, 0x40, row[offset:offset + 16])

    def clear(self) -> None:
        if self.available and Image is not None:
            self.display(Image.new("1", (self.width, self.height), 0))

    def off(self) -> None:
        if self.available:
            try:
                self._command(0xAE)
            except OSError:
                pass


# Backwards-compatible alias: the class was SSD1306-only before SH1106
# support was added.
SSD1306 = OledPanel


class StatusScreen(threading.Thread):
    """Shows IP, battery and mode so the robot is usable without a laptop."""

    daemon = True

    def __init__(self, provider) -> None:
        super().__init__(name="oled")
        self.panel = OledPanel()
        self.provider = provider
        self._running = True
        self._font = ImageFont.load_default() if ImageFont else None
        self._message = ""
        self._message_until = 0.0

    def notify(self, text: str, seconds: float = 3.0) -> None:
        self._message = text
        self._message_until = time.monotonic() + seconds

    def run(self) -> None:
        if not self.panel.available:
            return
        while self._running:
            try:
                self._draw()
            except Exception as exc:
                log.debug("OLED draw failed: %s", exc)
            time.sleep(1.0)
        self.panel.clear()
        self.panel.off()

    def _draw(self) -> None:
        image = Image.new("1", (self.panel.width, self.panel.height), 0)
        draw = ImageDraw.Draw(image)
        info = self.provider() or {}

        draw.text((0, 0), "RaspTank", font=self._font, fill=255)
        draw.line((0, 11, 127, 11), fill=255)

        if time.monotonic() < self._message_until:
            draw.text((0, 16), self._message[:21], font=self._font, fill=255)
            self.panel.display(image)
            return

        # Network line. On the access point the IP is fixed and useless, so
        # show the AP name instead -- that is what you need to connect.
        network = info.get("wifi") or {}
        if network.get("ap_active"):
            draw.text((0, 15), f"AP  {network.get('ap_ssid', 'rasp-tank')}"[:21],
                      font=self._font, fill=255)
            draw.text((0, 27), f"    {network.get('ap_address', '-')}"[:21],
                      font=self._font, fill=255)
        else:
            draw.text((0, 15), f"IP  {info.get('ip', '-')}"[:21],
                      font=self._font, fill=255)
            ssid = network.get("ssid") or ""
            label = f"NET {ssid}" if ssid else f"NET {network.get('mode', '-')}"
            draw.text((0, 27), label[:21], font=self._font, fill=255)

        battery = info.get("battery") or {}
        volts = battery.get("voltage", 0)
        percent = battery.get("percent", 0)
        draw.text((0, 39), f"Bat {volts:.2f}V {percent}%"[:21], font=self._font, fill=255)

        distance = info.get("distance")
        distance_text = "-" if distance is None else f"{distance:.0f}cm"
        mode = info.get("mode", "manual")
        draw.text((0, 51), f"{mode[:10]} {distance_text}"[:21], font=self._font, fill=255)

        # battery bar along the right edge
        draw.rectangle((104, 39, 126, 49), outline=255, fill=0)
        fill_width = int(21 * max(0, min(100, percent)) / 100)
        if fill_width:
            draw.rectangle((105, 40, 105 + fill_width, 48), outline=255, fill=255)

        self.panel.display(image)

    def shutdown(self) -> None:
        self._running = False
