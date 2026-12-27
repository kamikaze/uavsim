"""LSM303 compass over I2C."""

import struct
from math import atan2, degrees

from micropython import const

_MAG_ADDRESS = const(0x1E)
_MAG_MODE = const(0x02)
_MAG_OUT = const(0x03)


class LSM303:
    def __init__(self, i2c):
        self.i2c = i2c
        self._data = bytearray(6)
        i2c.writeto_mem(_MAG_ADDRESS, _MAG_MODE, b'\x00')  # continuous measurement

    def heading(self):
        """Magnetic heading in degrees, from -180 to 180, with the board level."""
        self.i2c.readfrom_mem_into(_MAG_ADDRESS, _MAG_OUT, self._data)
        x, _, y = struct.unpack('>hhh', self._data)  # the chip sends X, Z, Y
        return degrees(atan2(y, x))
