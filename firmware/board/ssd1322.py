"""SSD1322 256x64 greyscale OLED over 4-wire SPI."""

import time

import framebuf
from micropython import const

_SET_COLUMN_ADDRESS = const(0x15)
_WRITE_RAM = const(0x5C)
_SET_ROW_ADDRESS = const(0x75)

_INIT = (
    (0xFD, b'\x12'),  # unlock commands
    (0xA4, None),  # all pixels off
    (0x00, None),  # enable greyscale table
    (0x15, b'\x00\x74'),  # columns
    (0x75, b'\x00\x3f'),  # rows
    (0xB3, b'\x91'),  # clock divider and frequency
    (0xCA, b'\x3f'),  # multiplex ratio
    (0xA2, b'\x00'),  # display offset
    (0xA1, b'\x00'),  # start line
    (0xA0, b'\x14\x11'),  # remap, dual COM line mode
    (0xB5, b'\x00'),  # GPIO off
    (0xAB, b'\x01'),  # internal regulator
    (0xB4, b'\xa0\xfd'),  # display enhancement A
    (0xC1, b'\x9f'),  # contrast
    (0xC7, b'\x0f'),  # master contrast
    (0xB9, None),  # linear greyscale table
    (0xB1, b'\xe2'),  # phase length
    (0xD1, b'\xa2\x20'),  # display enhancement B
    (0xBB, b'\x1f'),  # precharge voltage
    (0xB6, b'\x08'),  # second precharge period
    (0xBE, b'\x07'),  # VCOMH
    (0xA6, None),  # normal mode
    (0xAF, None),  # sleep off
)

# The 256 pixels sit in the middle of the controller's 480, at 4 pixels per column.
_COLUMNS = bytes((28, 91))


class SSD1322(framebuf.FrameBuffer):
    def __init__(self, spi, dc, cs, reset, width=256, height=64):
        self.spi = spi
        self.dc = dc
        self.cs = cs
        self.width = width
        self.height = height
        self.buffer = bytearray(width * height // 2)
        super().__init__(self.buffer, width, height, framebuf.GS4_HMSB)

        cs.init(cs.OUT, value=1)
        dc.init(dc.OUT, value=0)
        reset.init(reset.OUT, value=0)
        time.sleep_ms(400)
        reset.value(1)
        time.sleep_ms(50)

        for command, data in _INIT:
            self._write(command, data)
        self.show()

    def _write(self, command, data=None):
        self.dc.value(0)
        self.cs.value(0)
        self.spi.write(bytes((command,)))
        self.cs.value(1)

        if data is not None:
            self.dc.value(1)
            self.cs.value(0)
            self.spi.write(data)
            self.cs.value(1)

    def show(self):
        self._write(_SET_COLUMN_ADDRESS, _COLUMNS)
        self._write(_SET_ROW_ADDRESS, bytes((0, self.height - 1)))
        self._write(_WRITE_RAM, self.buffer)
