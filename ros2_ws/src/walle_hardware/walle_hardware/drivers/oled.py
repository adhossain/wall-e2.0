"""
128x64 I2C OLED at 0x3C: SSD1306 or SH1106.

Two controllers are sold under the same "0.96/1.3 inch I2C OLED" label and
both answer at 0x3C, so the driver supports each and is told which:

  SSD1306  supports horizontal addressing mode (0x20/0x00), so a frame can
           be streamed in one run.
  SH1106   132x64 RAM but a 128 wide panel, so the visible area starts at
           column 2. Has NO addressing-mode command; each page must be
           positioned by hand. Sending SSD1306-style frames to one shows up
           as a screen full of random noise. This robot's panel is an SH1106.
"""

from __future__ import annotations

import logging
import time

from . import i2c

log = logging.getLogger(__name__)

try:
    from PIL import Image
except ImportError:  # pragma: no cover
    Image = None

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
    width = 128
    height = 64

    def __init__(self, address: int = 0x3C, controller: str = "sh1106") -> None:
        self.address = address
        self.available = False
        self.error = ""
        self.controller = controller.lower() if controller else "ssd1306"
        if self.controller not in ("ssd1306", "sh1106"):
            self.controller = "ssd1306"
        self.column_offset = 2 if self.controller == "sh1106" else 0

        if Image is None:
            self.error = "python3-pil not installed"
            return

        sequence = _INIT_SH1106 if self.controller == "sh1106" else _INIT_SSD1306
        # No probe first: these panels are write-only and NACK reads, so they
        # would always look absent. Attempt the init instead, and retry once
        # because the bus can take a moment to settle at boot.
        for attempt in range(2):
            try:
                for command in sequence:
                    i2c.write_byte_data(self.address, 0x00, command)
                self.available = True
                self.clear()
                return
            except OSError as exc:
                self.error = str(exc)
                if attempt == 0:
                    time.sleep(0.3)
        self.error = i2c.IMPORT_ERROR or f"no display at 0x{address:02X}"

    def _command(self, *values: int) -> None:
        for value in values:
            i2c.write_byte_data(self.address, 0x00, value)

    @staticmethod
    def pack(image) -> bytearray:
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
        buffer = self.pack(image)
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

    def on(self) -> None:
        if self.available:
            try:
                self._command(0xAF)
            except OSError:
                pass

    def off(self) -> None:
        if self.available:
            try:
                self._command(0xAE)
            except OSError:
                pass
