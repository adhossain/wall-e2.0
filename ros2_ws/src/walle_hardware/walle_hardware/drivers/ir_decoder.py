"""
Infrared remote decoding for the HAT's on-board 38 kHz receiver (GPIO12).

Handles both common consumer protocols and picks between them from the
leader pulse, so swapping remotes needs no code change. This robot's own
remote is a Sony SIRC-12.

The receiver is active-low: idle high, an IR burst ("mark") pulls it low.
So a falling edge starts a mark and a rising edge ends it. Marks and spaces
are timed separately, because the two protocols encode data in different
halves:

  NEC   leader 9000us mark + 4500us space, then 32 bits carried in the
        SPACES: 560us mark + 560us space = 0, + 1690us space = 1.
        A held key sends 9000us + 2250us repeat frames.
  SIRC  leader 2400us mark, then 12 bits carried in the MARKS:
        600us mark = 0, 1200us mark = 1, spaces constant at 600us.

Bits are LSB-first in both. Timestamps are lgpio's kernel nanoseconds, so
the timing holds up even while the rest of the process is busy.

Pure logic: feed it edges, it calls on_code(address, command) and
on_repeat(). The node does the GPIO and the keymap.
"""

from __future__ import annotations


class IrDecoder:
    NEC_LEADER_MARK_US = 7000       # >= this mark is an NEC leader
    NEC_START_SPACE_US = (3500, 5500)
    NEC_REPEAT_SPACE_US = (1600, 3000)
    NEC_SPACE_SPLIT_US = 1000       # space below = 0, above = 1
    NEC_BITS = 32

    SIRC_LEADER_MARK_US = (1900, 3200)
    SIRC_MARK_SPLIT_US = 900        # mark below = 0, above = 1
    SIRC_MARK_MAX_US = 1800
    SIRC_BITS = 12

    IDLE_RESET_US = 150_000         # long silence abandons a partial frame

    def __init__(self, on_code, on_repeat=None) -> None:
        self.on_code = on_code
        self.on_repeat = on_repeat
        self._state = "idle"
        self._bits: list[int] = []
        self._protocol = None
        self._last_fall = 0
        self._last_rise = 0

    def edge(self, level: int, timestamp_ns: int) -> None:
        if level == 0:
            # Falling edge: a mark begins, so the preceding space just ended.
            if self._last_rise:
                self._on_space((timestamp_ns - self._last_rise) / 1000.0)
            self._last_fall = timestamp_ns
        elif level == 1:
            # Rising edge: the mark just ended.
            if self._last_fall:
                self._on_mark((timestamp_ns - self._last_fall) / 1000.0)
            self._last_rise = timestamp_ns

    def _on_mark(self, mark_us: float) -> None:
        if mark_us >= self.NEC_LEADER_MARK_US:
            self._protocol = "nec"
            self._state = "leader_space"
            self._bits = []
            return
        low, high = self.SIRC_LEADER_MARK_US
        if low <= mark_us <= high:
            self._protocol = "sirc"
            self._state = "data"
            self._bits = []
            return
        if self._state != "data" or self._protocol != "sirc":
            return
        # SIRC carries its bits in the mark widths.
        if mark_us > self.SIRC_MARK_MAX_US or mark_us < 300:
            self._reset()
            return
        self._bits.append(1 if mark_us >= self.SIRC_MARK_SPLIT_US else 0)
        if len(self._bits) == self.SIRC_BITS:
            code = self._value(self._bits) & 0xFFF
            self._reset()
            self.on_code(0, code)

    def _on_space(self, space_us: float) -> None:
        if space_us >= self.IDLE_RESET_US:
            self._reset()
            return
        if self._state == "leader_space":
            low, high = self.NEC_START_SPACE_US
            if low <= space_us <= high:
                self._state = "data"
                self._bits = []
                return
            low, high = self.NEC_REPEAT_SPACE_US
            if low <= space_us <= high:
                if self.on_repeat:
                    self.on_repeat()     # held key: refresh, do not re-trigger
                self._state = "idle"
                return
            self._reset()
            return
        if self._state != "data" or self._protocol != "nec":
            return
        # NEC carries its bits in the space widths.
        if space_us < 300 or space_us > 3000:
            self._reset()
            return
        self._bits.append(1 if space_us >= self.NEC_SPACE_SPLIT_US else 0)
        if len(self._bits) == self.NEC_BITS:
            value = self._value(self._bits)
            self._reset()
            # The checksum (inverse command byte) is not enforced: plenty of
            # cheap remotes do not send a proper one, and an unchecked code
            # can still be mapped.
            self.on_code(value & 0xFF, (value >> 16) & 0xFF)

    def _reset(self) -> None:
        self._state = "idle"
        self._bits = []

    @staticmethod
    def _value(bits) -> int:
        value = 0
        for index, bit in enumerate(bits):
            if bit:
                value |= 1 << index
        return value
