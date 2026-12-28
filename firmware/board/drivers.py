"""The real sensors and servos: how to set up each chip and read its bytes. What they mean is in sensors.py.

main.py loads this only when config.py asks for real hardware.
"""

import time

import pyb
from machine import I2C, SPI, UART, Pin
from sensors import AIRSPEED, BAROMETER, COMPASS, GPS, HEIGHT, IMU


class Imu:
    """ICM-42688-P on SPI, 50 samples per second, up to 2000 degrees per second and 16 g."""

    def __init__(self, config):
        self._spi = SPI(config.IMU_SPI_BUS, baudrate=5_000_000, polarity=0, phase=0)
        self._cs = Pin(config.IMU_CS_PIN, Pin.OUT, value=1)
        self._write(0x11, 0x01)  # Reset
        time.sleep_ms(2)

        if self._read(0x75, 1)[0] != 0x47:
            raise OSError('No ICM-42688-P')

        self._write(0x4F, 0x09)  # Gyroscope 2000 degrees per second, 50 Hz
        self._write(0x50, 0x09)  # Accelerometer 16 g, 50 Hz
        self._write(0x4E, 0x0F)  # Both on, low noise
        time.sleep_ms(50)
        self._read_at = time.ticks_us()
        self.seconds = 0.02

    def _transfer(self, data):
        self._cs.value(0)
        self._spi.write_readinto(data, data)
        self._cs.value(1)
        return data

    def _write(self, register, value):
        self._transfer(bytearray((register, value)))

    def _read(self, register, size):
        data = bytearray(size + 1)
        data[0] = register | 0x80
        return self._transfer(data)[1:]

    def take(self):
        if not self._read(0x2D, 1)[0] & 0x08:  # Data ready
            return None

        data = bytes(self._read(0x1F, 12))
        now = time.ticks_us()
        # Whole samples, because the chip has a steadier clock than this loop.
        self.seconds = 0.02 * max(1, round(time.ticks_diff(now, self._read_at) / 20000))
        self._read_at = now
        return data


class Timed:
    """A sensor on the I2C bus that is read at fixed times."""

    def __init__(self, i2c, address, interval_ms, setup=(), register=None, size=2):
        self._i2c, self._address, self._interval = i2c, address, interval_ms
        self._register, self._size = register, size
        self._read_at = time.ticks_ms()

        for where, value in setup:
            i2c.writeto_mem(address, where, bytes((value,)))

    def take(self):
        now = time.ticks_ms()
        if time.ticks_diff(now, self._read_at) < self._interval:
            return None

        self._read_at = now
        if self._register is None:
            return self._i2c.readfrom(self._address, self._size)
        return self._i2c.readfrom_mem(self._address, self._register, self._size)


class Receiver:
    """A GPS receiver on a serial port. Set it to 10 fixes per second and a matching speed of the port."""

    def __init__(self, config):
        self._uart = UART(config.GPS_UART, config.GPS_BAUD, timeout=0, rxbuf=512)
        self._rest = b''

    def take(self):
        if b'\n' not in self._rest:
            self._rest = (self._rest + (self._uart.read(256) or b''))[-512:]

        line, end, rest = self._rest.partition(b'\n')
        if not end:
            return None

        self._rest = rest
        return line.strip()


def sources(config, names):
    """Opens the real sensors with these names. Raises OSError for one that does not answer."""
    i2c = None
    found = {}

    for name in names:
        if name == IMU:
            found[name] = Imu(config)
        elif name == GPS:
            found[name] = Receiver(config)
        else:
            i2c = i2c or I2C(config.I2C_BUS, freq=400_000)
            if name == COMPASS:  # 15 samples per second, 1.3 gauss, all the time
                found[name] = Timed(i2c, 0x1E, 67, ((0x00, 0x10), (0x01, 0x20), (0x02, 0x00)), 0x03, 6)
            elif name == BAROMETER:  # 25 samples per second, low-pass filter, whole values only
                found[name] = Timed(i2c, 0x5C, 40, ((0x10, 0x3A),), 0x28, 3)
            elif name == AIRSPEED:
                found[name] = Timed(i2c, 0x28, 50, size=4)
            elif name == HEIGHT:
                found[name] = Timed(i2c, 0x66, 50, register=0x00, size=2)
                i2c.readfrom_mem(0x66, 0x00, 2)

    return found


class Servos:
    """Moves the real controls, with 50 pulses per second."""

    PERIOD_US = 20000

    def __init__(self, config):
        self._channels = []
        timers = {}

        for name, wiring in config.SERVOS.items():
            if wiring is not None:
                pin, number, channel, middle, travel = wiring
                timer = timers.get(number) or pyb.Timer(number, freq=50)
                timers[number] = timer
                output = timer.channel(channel, pyb.Timer.PWM, pin=pyb.Pin(pin), pulse_width_percent=0)
                self._channels.append((name, output, middle, travel))

    def write(self, controls):
        for name, output, middle, travel in self._channels:
            value = getattr(controls, name)
            if value is not None:
                output.pulse_width_percent((middle + travel * value) * 100 / self.PERIOD_US)
