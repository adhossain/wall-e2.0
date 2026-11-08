"""
GPIO edges straight from the kernel's character device, event-driven.

lgpio's alert thread polls its lines about 870 times a second even when the
pin never changes (measured: ~25% of a core at the 600 MHz sleep clock, for an
IR receiver nobody was pressing). The kernel's GPIO v2 line-event interface
does the same job with a blocking read: no edges, no CPU. Plain ioctl + read,
so no extra package (libgpiod) is needed.

    watcher = EdgeWatcher(12, lambda level, ns: ...)   # level 1 rising, 0 falling
    watcher.close()

Raises OSError if the line can't be requested (busy, no permission, old
kernel); callers fall back to lgpio.
"""

from __future__ import annotations

import fcntl
import os
import select
import struct
import threading

# linux/gpio.h, uAPI v2
_FLAG_INPUT = 1 << 2
_FLAG_EDGE_RISING = 1 << 4
_FLAG_EDGE_FALLING = 1 << 5
_EVENT_RISING = 1
_REQUEST_SIZE = 592                      # struct gpio_v2_line_request
_GET_LINE_IOCTL = (3 << 30) | (_REQUEST_SIZE << 16) | (0xB4 << 8) | 0x07
_EVENT = struct.Struct("=QIIII6I")       # struct gpio_v2_line_event, 48 bytes


def _line_request(pin: int, consumer: bytes) -> bytearray:
    req = bytearray(_REQUEST_SIZE)
    struct.pack_into("=I", req, 0, pin)                                  # offsets[0]
    req[256:256 + len(consumer[:31])] = consumer[:31]                    # consumer[32]
    struct.pack_into("=Q", req, 288, _FLAG_INPUT | _FLAG_EDGE_RISING | _FLAG_EDGE_FALLING)
    struct.pack_into("=II", req, 560, 1, 64)                             # num_lines, event buffer
    return req


class EdgeWatcher:
    def __init__(self, pin: int, on_edge, chip: str = "/dev/gpiochip0",
                 consumer: str = "walle") -> None:
        self.on_edge = on_edge
        req = _line_request(pin, consumer.encode())
        chip_fd = os.open(chip, os.O_RDONLY | os.O_CLOEXEC)
        try:
            fcntl.ioctl(chip_fd, _GET_LINE_IOCTL, req, True)
        finally:
            os.close(chip_fd)
        self.fd = struct.unpack_from("=i", req, _REQUEST_SIZE - 4)[0]
        if self.fd <= 0:
            raise OSError(f"GPIO{pin}: kernel returned no line handle")
        self.dropped = 0               # edges the kernel lost (its queue overflowed)
        self._last_seq = None
        self._running = True
        self._thread = threading.Thread(target=self._loop, name=f"gpio{pin}-edges", daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        size = _EVENT.size
        while self._running:
            # Blocks until an edge (or once a second, to notice close()).
            ready, _, _ = select.select([self.fd], [], [], 1.0)
            if not ready:
                continue
            try:
                data = os.read(self.fd, size * 64)
            except OSError:
                break
            for offset in range(0, len(data) - size + 1, size):
                timestamp_ns, kind, _line, _seq, line_seq, *_ = _EVENT.unpack_from(data, offset)
                if self._last_seq is not None and line_seq > self._last_seq + 1:
                    self.dropped += line_seq - self._last_seq - 1
                self._last_seq = line_seq
                self.on_edge(1 if kind == _EVENT_RISING else 0, timestamp_ns)

    def close(self) -> None:
        self._running = False
        self._thread.join(timeout=2.0)
        try:
            os.close(self.fd)
        except OSError:
            pass
